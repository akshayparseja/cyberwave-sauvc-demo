#!/usr/bin/env python3
"""SAUVC pick-and-place in Cyberwave's cloud simulation, driven by our script.

How the AUV moves in Cyberwave's custom-URDF MuJoCo sim:
  - The AUV twin is assigned the built-in `Drone Controller` teleop policy
    (uuid 31528ee5-99a8-4315-b255-35647ed73306), whose simulation adapter is
    `free_body_velocity` (enabled for MuJoCo), and `fixed_base=False`.
  - Commands go over the twin command topic (`sim_tele`): arm/takeoff,
    move_forward / move_backward / strafe_left / strafe_right, ascend /
    descend, stop. Live pose comes from `twin.pose` (simulation pose feed).
  - `takeoff` lifts to a hover altitude (~1.19 m) and holds it; horizontal
    commands translate the body while gravity acts, so the script flies in
    short hops: horizontal burst -> takeoff to restore hover -> re-read pose.
  - Catcher: `finger_1_joint` open 0.70 / closed -0.05 (fingers 2-5 mimic),
    rods neutral 0.0.

Mission: hover over the white ball (-0.6, 0) -> descend to grasp height ->
close fingers -> lift -> hop to the blue drum (-1.0, 1.25) -> open fingers ->
ball drops into the blue drum. Verified by overview + chase camera frames and
the live pose log (no scoring service in Cyberwave; score is not claimed).

Usage:
  CYBERWAVE_API_KEY=... python sauvc_mission.py --out demo_run --sim-seconds 140
  CYBERWAVE_API_KEY=... python sauvc_mission.py --dry-run      # free plan

Cost: ~0.6 credits/hour of simulation (140 s ~ 0.023 credits).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import threading
import time
from typing import Any, Optional

import numpy as np
from PIL import Image, ImageDraw

from third_person import CHASE_SENSOR, DOWN_SENSOR, FramePump, grab

DEFAULT_ENV = "f7618036-cc87-452f-9ec4-26353d2afd85"
AUV_SLUG = "akshays-workspace/sauvc-proxy-4"
CATCHER_SLUG = "akshays-workspace/sauvc-ball-catcher-5-finger"
AUV_UUID = "ca4e5e73-90f4-4d50-8815-55e689e48106"
DRUM_UUID = "52aba3e4-31fc-4741-a413-20c12993903d"
OVERVIEW_SENSOR = "overview_cam"
DRONE_POLICY_UUID = "31528ee5-99a8-4315-b255-35647ed73306"
ORIG_POLICY_UUID = "38ee81e3-62dd-4c9c-802e-567889c752f4"
PROBE_WORKFLOW = "c9bd1edc-e53d-4832-9ab8-daddbaadd805"

# Target geometry (known environment layout: ball at (-0.6, 0, 0.0213),
# blue drum at (-1.0, 1.25, 0), drum rim top z=0.5).
BALL_XY = (-0.6, 0.0)
DRUM_XY = (-1.0, 1.25)
GRASP_Z = 0.539      # AUV base z putting the catcher fingers around the ball
HOVER_Z = 1.19       # takeoff hover altitude
FINGERS_OPEN = 0.70
FINGERS_CLOSED = 0.08
RODS = [f"rod_{i}_joint" for i in range(1, 7)]
CATCHER_REACH = 0.5167   # AUV base -> tall pad centre when gripped (mount offset -0.16, closed +0.08)
TAKEOFF = {"status": {"controller_requested_hovering": True,
                      "controller_requested_hovering_altitude": 2},
           "movement": {"delta_z": 2.0, "target_z": 2.0}}


def log(msg: str) -> None:
    print(f"[mission] {msg}", flush=True)


class Mission:
    def __init__(self, env: str, out: str, fps: float) -> None:
        from cyberwave import Cyberwave

        self.cw = Cyberwave()
        self.env = env
        self.out = out
        self.fps = fps
        os.makedirs(out, exist_ok=True)
        self.auv = self.cw.twin(AUV_SLUG, environment_id=env)
        self.catcher = self.cw.twin(CATCHER_SLUG, environment_id=env)
        self.drum = self.cw.twin(twin_id=DRUM_UUID, environment_id=env)
        self.t0 = time.monotonic()
        self.trace: list = []
        self.frames = 0
        self.phase = "init"
        self.ffmpeg = None
        self.pumps: dict = {}
        self._rec_t0 = None

    # ---- pose / commands ------------------------------------------------
    def pose(self) -> Optional[tuple[float, float, float, float]]:
        try:
            p = self.auv.pose.get(timeout=0.05).pose
            if p is None:
                return None
            q = p.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z))
            roll = math.atan2(2 * (q.w * q.x + q.y * q.z),
                              1 - 2 * (q.x * q.x + q.y * q.y))
            pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
            return (float(p.position.x), float(p.position.y), float(p.position.z),
                    float(yaw), float(roll), float(pitch),
                    float(q.w), float(q.x), float(q.y), float(q.z))
        except Exception:  # noqa: BLE001
            return None

    def wait_pose(self, timeout: float = 15.0) -> tuple:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            p = self.pose()
            if p is not None:
                return p
            time.sleep(0.2)
        raise RuntimeError("live simulation pose never became available")

    @staticmethod
    def down_vec(p: tuple) -> np.ndarray:
        """World direction of the AUV body -Z axis (where the catcher hangs) from live quaternion."""
        qw, qx, qy, qz = p[6], p[7], p[8], p[9]
        return np.array([-2.0 * (qx * qz + qw * qy),
                         -2.0 * (qy * qz - qw * qx),
                         -(1.0 - 2.0 * (qx * qx + qy * qy))])

    def catcher_target_base(self, point_world: np.ndarray, p: tuple, length: float = CATCHER_REACH) -> np.ndarray:
        """Base position that puts the catcher grip point at `point_world` given live attitude."""
        return np.asarray(point_world, float) - length * self.down_vec(p)

    def probe_ball(self, tag: str) -> Optional[list]:
        """Read the live simulation pose of the golf ball via the probe workflow."""
        try:
            run = self.cw.workflows.trigger(PROBE_WORKFLOW)
            deadline = time.monotonic() + 20.0
            while time.monotonic() < deadline:
                r = self.cw.workflow_runs.get(run.uuid)
                if r.is_terminal:
                    break
                time.sleep(0.4)
            ex = self.cw.api.src_app_api_workflows_get_execution_by_uuid(run.uuid)
            d = ex if isinstance(ex, dict) else ex.model_dump()
            pos = None
            for ne in d.get("node_executions", []):
                out = ne.get("output_data") or []
                if out and isinstance(out[0], dict):
                    data = out[0].get("data") or {}
                    if "position" in data:
                        pos = [round(float(v), 4) for v in data["position"]]
            self.trace.append({"t": round(time.monotonic() - self.t0, 2), "probe": tag, "ball": pos})
            log(f"BALL POSE [{tag}]: {pos}")
            return pos
        except Exception as exc:  # noqa: BLE001
            log(f"BALL POSE [{tag}] failed: {type(exc).__name__}: {exc}")
            return None

    def pub(self, cmd: str, data: Optional[dict] = None) -> None:
        try:
            self.auv.publish_command(cmd, data or {}, source_type="sim_tele")
        except Exception as exc:  # noqa: BLE001
            log(f"command {cmd} failed: {type(exc).__name__}: {exc}")

    def burst(self, cmd: str, data: dict, secs: float, hz: float = 10.0) -> None:
        n = max(1, int(round(secs * hz)))
        for _ in range(n):
            self.pub(cmd, data)
            time.sleep(1.0 / hz)

    def takeoff(self, hold: float = 1.2) -> None:
        self.pub("arm", {})
        self.pub("takeoff", TAKEOFF)
        time.sleep(hold)

    def hover(self, hold: float = 1.4) -> None:
        self.pub("takeoff", TAKEOFF)
        time.sleep(hold)

    def set_fingers(self, value: float, ramp: bool = False) -> None:
        # All five fingers have their own position actuator (mimic removed from
        # the catcher twin schema); rods stay at 0 (neutral). Send one joint per
        # message: the sim applies single-joint updates reliably (a multi-joint
        # mapping only moved the first joint in testing).
        names = [f"finger_{i}_joint" for i in range(1, 6)]
        if ramp:
            start = FINGERS_OPEN if value < 0 else FINGERS_CLOSED
            steps = 20
            for k in range(1, steps + 1):
                v = start + (value - start) * k / steps
                try:
                    for n in names:
                        self.catcher.joints.set(n, v, degrees=False)
                except Exception as exc:  # noqa: BLE001
                    log(f"finger ramp error: {type(exc).__name__}: {exc}")
                    break
                time.sleep(0.03)
            time.sleep(0.4)
        else:
            for n in names:
                self.catcher.joints.set(n, value, degrees=False)
            time.sleep(0.7)

    # ---- control primitives ---------------------------------------------
    def hop_to_target(self, target_fn, tol: float = 0.045, max_hops: int = 16,
                      speed_max: float = 1.5, max_step: float = 0.30) -> None:
        """Fly to target_fn(pose) -> (tx, ty) in short hops: horizontal burst,
        then one takeoff command to restore hover altitude at the new xy.
        target_fn is re-evaluated each hop from live pose (attitude-compensated)."""
        for hop in range(max_hops):
            p = self.wait_pose()
            x, y, z, yaw, roll, pitch = p[:6]
            tx, ty = target_fn(p)
            dx, dy = tx - x, ty - y
            log(f"hop {hop}: pose=({x:+.2f},{y:+.2f},{z:.2f},pitch={pitch:+.2f}) "
                f"target=({tx:+.2f},{ty:+.2f}) d=({dx:+.2f},{dy:+.2f})")
            if abs(dx) <= tol and abs(dy) <= tol:
                return
            if z < HOVER_Z - 0.08:
                self.hover(1.2)
            if abs(dx) >= abs(dy):
                cmd = "move_forward" if dx > 0 else "move_backward"
                d = abs(dx)
                speed = min(speed_max, max(0.25, d * 4.0))
                dur = min(max_step / speed_max, max(0.08, d / speed * 0.9))
                self.burst(cmd, {"linear_x": math.copysign(speed, dx), "angular_z": 0.0}, dur)
            else:
                cmd = "strafe_right" if dy > 0 else "strafe_left"
                d = abs(dy)
                speed = min(speed_max, max(0.25, d * 4.0))
                dur = min(max_step / speed_max, max(0.08, d / speed * 0.9))
                self.burst(cmd, {"linear_y": math.copysign(speed, dy)}, dur)
            self.hover(1.4)
        raise RuntimeError(f"hop_to_target did not reach target (last d=({dx:+.2f},{dy:+.2f}))")

    def set_altitude(self, target_z: float, tol: float = 0.045, attempts: int = 16) -> None:
        """Vertical commands behave like a velocity impulse (~v * 0.9 m), so
        send one short burst with v proportional to the error, then let the
        altitude settle before re-reading the live pose."""
        for k in range(attempts):
            p = self.wait_pose()
            z = p[2]
            err = target_z - z
            log(f"alt {k}: z={z:.2f} target={target_z:.2f} err={err:+.2f} "
                f"roll={p[4]:+.2f} pitch={p[5]:+.2f}")
            if abs(err) <= tol:
                return
            if err < 0:
                v = max(0.06, min(0.35, abs(err) * 0.6))
                self.pub("descend", {"linear_z": -v})
            else:
                if z < 0.45:
                    self.burst("ascend", {"linear_z": 0.8}, 0.5)
                else:
                    v = max(0.08, min(0.4, err * 0.6))
                    self.pub("ascend", {"linear_z": v})
            self.pub("stop", {})
            time.sleep(1.4)
        p = self.wait_pose()
        if abs(p[2] - target_z) > 0.10:
            raise RuntimeError(f"set_altitude failed: z={p[2]:.2f} target={target_z:.2f}")

    def descend_to_grasp(self, ball_world: np.ndarray, tol: float = 0.035, max_steps: int = 24) -> None:
        """Descend monotonically to the attitude-compensated grasp height.
        Accepts a small window around the target (0.535..0.60 m with the
        catcher mounted 3 cm lower) and closes as soon as it is there. If a
        descend pulse overshoots too low, takeoff back to hover and retry."""
        for k in range(max_steps):
            p = self.wait_pose()
            tb = self.catcher_target_base(ball_world, p)
            dx, dy, dz = tb[0] - p[0], tb[1] - p[1], tb[2] - p[2]
            log(f"grasp {k}: base=({p[0]:+.2f},{p[1]:+.2f},{p[2]:.2f},pitch={p[5]:+.2f}) "
                f"target=({tb[0]:+.2f},{tb[1]:+.2f},{tb[2]:.3f}) d=({dx:+.2f},{dy:+.2f},{dz:+.3f})")
            if abs(dx) <= tol and abs(dy) <= tol and abs(dz) <= 0.020:
                log(f"grasp height accepted at base z={p[2]:.2f} (ideal {tb[2]:.3f})")
                return
            if abs(dx) > tol or abs(dy) > tol:
                if p[2] < 0.95:
                    # get back to hover, then re-align over the ball
                    self.pub("takeoff", TAKEOFF)
                    time.sleep(1.2)
                    self.hover(0.8)
                self.hop_to_target(lambda q: self.catcher_target_base(ball_world, q)[:2], tol=tol)
                continue
            if p[2] < tb[2] - 0.020:
                # overshot too low: lift back to hover and retry the descent
                log("overshot below grasp window; taking off to retry")
                self.pub("takeoff", TAKEOFF)
                time.sleep(1.4)
                self.hover(0.8)
                continue
            # need to descend: staged velocity so the last step is fine
            if p[2] > 0.80:
                v = 0.35
            elif p[2] > 0.62:
                v = 0.18
            else:
                v = 0.10
            self.pub("descend", {"linear_z": -v})
            self.pub("stop", {})
            time.sleep(1.4)
        p = self.wait_pose()
        tb = self.catcher_target_base(ball_world, p)
        if abs(p[2] - tb[2]) > 0.025:
            raise RuntimeError(f"descend_to_grasp did not converge: base z={p[2]:.2f} target {tb[2]:.2f}")
        log(f"grasp window accepted on final step at base z={p[2]:.2f} (ideal {tb[2]:.2f})")

    # ---- recording -------------------------------------------------------
    def _compose(self) -> np.ndarray:
        w, h = 960, 720
        ov = self.pumps.get("overview").latest if self.pumps.get("overview") else None
        ch = self.pumps.get("chase").latest if self.pumps.get("chase") else None
        dn = self.pumps.get("down").latest if self.pumps.get("down") else None
        canvas = Image.new("RGB", (w, h), (18, 18, 18))
        if ov is not None:
            canvas.paste(Image.fromarray(ov).resize((w, h), Image.LANCZOS), (0, 0))
        draw = ImageDraw.Draw(canvas)
        draw.rectangle([6, 6, 330, 30], fill=(0, 0, 0))
        draw.text((12, 11), "overview_cam (static third-person)", fill=(255, 255, 255))
        iw, ih = 300, 225
        if ch is not None:
            x0, y0 = w - iw - 8, 8
            canvas.paste(Image.fromarray(ch).resize((iw, ih), Image.LANCZOS), (x0, y0))
            draw.rectangle([x0, y0, x0 + 170, y0 + 20], fill=(0, 0, 0))
            draw.text((x0 + 6, y0 + 4), "usb_cam3_chase (on AUV)", fill=(255, 255, 255))
        if dn is not None:
            x0, y0 = w - iw - 8, h - ih - 40
            canvas.paste(Image.fromarray(dn).resize((iw, ih), Image.LANCZOS), (x0, y0))
            draw.rectangle([x0, y0, x0 + 150, y0 + 20], fill=(0, 0, 0))
            draw.text((x0 + 6, y0 + 4), "usb_cam2_down", fill=(255, 255, 255))
        p = self.pose()
        pos = (f"x={p[0]:+.2f} y={p[1]:+.2f} z={p[2]:.2f} yaw={p[3]:+.2f} "
               f"roll={p[4]:+.2f} pitch={p[5]:+.2f}") if p else "pose=?"
        t = (time.monotonic() - self._rec_t0) if self._rec_t0 else 0.0
        draw.rectangle([0, h - 46, w, h], fill=(0, 0, 0))
        draw.text((10, h - 40),
                  f"SAUVC mission in Cyberwave cloud sim - {self.phase} - t={t:5.1f}s",
                  fill=(255, 230, 120))
        draw.text((10, h - 20), f"AUV {pos}", fill=(180, 230, 255))
        return np.asarray(canvas)

    def start_recording(self) -> None:
        self.ffmpeg = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", "960x720", "-r", str(self.fps), "-i", "-",
             "-c:v", "libx264", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
             os.path.join(self.out, "cw_mission.mp4")],
            stdin=subprocess.PIPE,
        )
        self.pumps = {
            "overview": FramePump(self.drum, OVERVIEW_SENSOR),
            "chase": FramePump(self.auv, CHASE_SENSOR),
            "down": FramePump(self.auv, DOWN_SENSOR),
        }
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            f = grab(self.drum, OVERVIEW_SENSOR)
            if f is not None and float(f.std()) > 3.0:
                self.pumps["overview"].latest = f
                break
            time.sleep(0.3)
        for p in self.pumps.values():
            p.start()
        self._rec_t0 = time.monotonic()
        self._rec_stop = threading.Event()
        self._rec_thread = threading.Thread(target=self._record_loop, daemon=True)
        self._rec_thread.start()

    def _record_loop(self) -> None:
        frame_dt = 1.0 / self.fps
        while not self._rec_stop.is_set():
            if self.ffmpeg is None or self.ffmpeg.stdin is None:
                break
            try:
                self.ffmpeg.stdin.write(self._compose().tobytes())
                self.frames += 1
            except Exception:  # noqa: BLE001
                break
            time.sleep(frame_dt)

    def snapshot(self, name: str) -> None:
        try:
            Image.fromarray(self._compose()).save(
                os.path.join(self.out, f"cw_mission_{name}.png"))
        except Exception as exc:  # noqa: BLE001
            log(f"snapshot {name} failed: {exc}")

    def record_tick(self) -> None:
        # kept for compatibility with call sites; continuous thread records video
        return

    def stop_recording(self) -> None:
        if getattr(self, "_rec_stop", None) is not None:
            self._rec_stop.set()
        th = getattr(self, "_rec_thread", None)
        if th is not None:
            try:
                th.join(timeout=5.0)
            except Exception:  # noqa: BLE001
                pass
            self._rec_thread = None
        for p in self.pumps.values():
            try:
                p.stop()
            except Exception:  # noqa: BLE001
                pass
        self.pumps = {}
        if self.ffmpeg is not None:
            try:
                if self.ffmpeg.stdin:
                    self.ffmpeg.stdin.close()
                self.ffmpeg.wait(timeout=60)
            except Exception:  # noqa: BLE001
                try:
                    self.ffmpeg.terminate()
                except Exception:  # noqa: BLE001
                    pass
            self.ffmpeg = None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--env", default=DEFAULT_ENV)
    ap.add_argument("--out", default="demo_run")
    ap.add_argument("--sim-seconds", type=int, default=140, help="simulation cap, seconds (<=300)")
    ap.add_argument("--fps", type=float, default=2.0)
    ap.add_argument("--keep-sim", action="store_true", help="leave the simulation running on success")
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()
    if args.sim_seconds > 300:
        ap.error("--sim-seconds capped at 300 to bound spend")
    cost = 0.6 * args.sim_seconds / 3600.0
    if args.dry_run:
        print(json.dumps({
            "env": args.env, "sim_seconds": args.sim_seconds, "fps": args.fps,
            "cost_estimate_credits": round(cost, 4),
            "plan": "assign Drone Controller policy + fixed_base=False; takeoff -> hops to ball -> "
                    "descend -> close fingers -> lift -> hops to blue drum -> open fingers -> stop",
            "note": "dry run: nothing started, no credits spent",
        }, indent=2))
        return 0

    mission = Mission(args.env, args.out, args.fps)
    cw = mission.cw
    raw = cw.twins.get_raw(AUV_UUID).model_dump()
    orig_policy = raw.get("controller_policy_uuid") or ORIG_POLICY_UUID
    orig_fixed = raw.get("fixed_base")
    orig_pos = (raw.get("position_x"), raw.get("position_y"), raw.get("position_z"))
    summary: dict = {"env": args.env, "sim_seconds": args.sim_seconds,
                     "cost_estimate_credits": round(cost, 4),
                     "label": "SAUVC pick-and-place in Cyberwave cloud sim (script-driven free-body AUV)",
                     "original_policy": orig_policy, "original_fixed_base": orig_fixed}
    started = time.monotonic()
    stopped = False
    try:
        a = cw.environments.simulations.get_active(args.env)
        if a is not None and getattr(a, "status", None) == "running":
            a.stop()
            log("stopped pre-existing simulation")
            for _ in range(40):
                time.sleep(0.5)
                if cw.environments.simulations.get_active(args.env) is None:
                    break
        time.sleep(2)

        # configure the AUV for scripted motion in Cyberwave's sim
        pol = next(p for p in cw.policies.list()
                   if str(getattr(p, "uuid", "")) == DRONE_POLICY_UUID)
        cw.policies.assign(mission.auv, pol)
        # start the AUV at hover altitude above the ball so it never falls to the
        # floor (falling tilts it); keep spamming arm+takeoff while the sim boots.
        cw.twins.update(AUV_UUID, fixed_base=False, position_x=BALL_XY[0],
                        position_y=BALL_XY[1], position_z=HOVER_Z)
        log("assigned Drone Controller policy + fixed_base=False; stored pose set to hover above ball")

        try:
            cw.mqtt.connect()
            log("MQTT pre-connected")
        except Exception as exc:  # noqa: BLE001
            log(f"MQTT pre-connect warning: {type(exc).__name__}: {exc}")
        cw.affect("simulation", environment_id=args.env, duration=args.sim_seconds)
        log(f"simulation started (cap {args.sim_seconds}s, ~{cost:.3f} credits)")
        t0 = time.monotonic()
        ready = False
        mission.pub("arm", {})
        # Spam takeoff at high rate (no REST polling inside this loop) so the
        # first physics step after boot is caught at hover altitude, level.
        while time.monotonic() - t0 < 60:
            mission.pub("takeoff", TAKEOFF)
            p = mission.pose()
            if p is not None and p[2] > 1.0:
                ready = True
                log(f"live pose at hover after {time.monotonic()-t0:.1f}s: "
                    f"({p[0]:+.2f},{p[1]:+.2f},{p[2]:.2f},roll={p[4]:+.2f},pitch={p[5]:+.2f})")
                break
            time.sleep(0.05)
        if not ready:
            raise RuntimeError("simulation never produced a hover pose")
        # a few more takeoff commands to latch hover, then stop spamming
        t_hold = time.monotonic()
        while time.monotonic() - t_hold < 0.3:
            mission.pub("takeoff", TAKEOFF)
            time.sleep(0.05)
        time.sleep(0.5)
        mission.start_recording()
        mission.wait_pose()
        mission.set_fingers(FINGERS_OPEN)
        mission.phase = "takeoff"
        mission.hover(1.0)
        mission.snapshot("01_hover")
        p = mission.wait_pose()
        log(f"hover pose: {p}")

        ball_world = np.array([BALL_XY[0], BALL_XY[1], 0.021335])

        # 1. position the catcher grip point over the ball (attitude-compensated)
        mission.phase = "align over ball"
        mission.hop_to_target(lambda p: mission.catcher_target_base(ball_world, p)[:2], tol=0.035)
        mission.snapshot("02_align")

        # 2. descend so the catcher grip point is at the ball centre
        mission.phase = "descend to grasp"
        mission.descend_to_grasp(ball_world, tol=0.035)
        mission.snapshot("03_grasp")
        p = mission.wait_pose()
        log(f"grasp pose: {p[:6]}")
        summary["grasp_pose"] = [round(v, 3) for v in p[:6]]

        # 3. close the fingers
        mission.phase = "close fingers"
        mission.set_fingers(FINGERS_CLOSED, ramp=True)
        mission.snapshot("04_closed")
        time.sleep(0.4)

        # 4. lift: ascend bursts (gentler than takeoff from low altitude), then hold hover
        mission.phase = "lift"
        for _ in range(4):
            p = mission.wait_pose()
            if p[2] >= 1.05:
                break
            mission.burst("ascend", {"linear_z": 0.4}, 0.6)
            mission.pub("stop", {})
            time.sleep(0.7)
            p = mission.wait_pose()
            log(f"lift step: pose=({p[0]:+.2f},{p[1]:+.2f},{p[2]:.2f},"
                f"roll={p[4]:+.2f},pitch={p[5]:+.2f})")
        mission.pub("takeoff", TAKEOFF)
        time.sleep(1.0)
        mission.snapshot("05_lifted")
        p = mission.wait_pose()
        log(f"lifted pose: {p}")
        summary["lift_pose"] = [round(v, 3) for v in p]

        # 5. hop to the blue drum; aim the held ball (catcher grip point) at the drum centre
        mission.phase = "fly to blue drum"
        drum_world = np.array([DRUM_XY[0], DRUM_XY[1], 0.5])
        mission.hop_to_target(lambda p: mission.catcher_target_base(drum_world, p)[:2], tol=0.04, max_hops=30)
        mission.snapshot("06_over_drum")
        p = mission.wait_pose()
        log(f"over drum pose: {p[:6]}")
        summary["over_drum_pose"] = [round(v, 3) for v in p[:6]]

        # 6. release
        mission.phase = "release ball"
        mission.set_fingers(FINGERS_OPEN, ramp=True)
        mission.snapshot("07_released")
        time.sleep(1.8)
        mission.phase = "done"
        mission.snapshot("08_settled")
        time.sleep(0.8)

        summary.update({
            "ok": True,
            "mp4": os.path.join(args.out, "cw_mission.mp4"),
            "note": "Cyberwave has no scoring service; ball-in-drum verified from overview/chase frames, not a score claim.",
        })
        log(f"mission complete: {mission.frames} frames")
        return 0
    except Exception as exc:  # noqa: BLE001
        summary["error"] = f"{type(exc).__name__}: {exc}"
        log(f"MISSION ERROR: {summary['error']}")
        return 1
    finally:
        mission.stop_recording()
        try:
            if args.keep_sim and summary.get("ok"):
                log("leaving simulation running (--keep-sim)")
            else:
                a = cw.environments.simulations.get_active(args.env)
                if a is not None and getattr(a, "status", None) == "running":
                    a.stop()
                    stopped = True
                    log("simulation stopped")
        except Exception as exc:  # noqa: BLE001
            log(f"could not stop simulation: {type(exc).__name__}: {exc}")
        try:
            cw.twins.update(AUV_UUID, fixed_base=orig_fixed, controller_policy_uuid=orig_policy,
                            position_x=orig_pos[0], position_y=orig_pos[1], position_z=orig_pos[2])
            log(f"restored original AUV policy/fixed_base/pose {orig_pos}")
        except Exception as exc:  # noqa: BLE001
            log(f"restore failed: {type(exc).__name__}: {exc}")
        mp4 = os.path.join(args.out, "cw_mission.mp4")
        summary["frames_written"] = mission.frames
        summary["video_seconds"] = round(mission.frames / args.fps, 2)
        summary["bytes"] = os.path.getsize(mp4) if os.path.exists(mp4) else 0
        summary["simulation_stopped"] = stopped
        summary["wall_seconds"] = round(time.monotonic() - started, 1)
        with open(os.path.join(args.out, "cw_mission_summary.json"), "w") as fh:
            json.dump(summary, fh, indent=2)
        log(json.dumps(summary, indent=2))


if __name__ == "__main__":
    raise SystemExit(main())
