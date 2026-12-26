#!/usr/bin/env python3
"""Third-person recording of the Cyberwave cloud simulation.

Adds a chase camera sensor (`usb_cam3_chase`) on the AUV twin that looks at the
AUV, its catcher, the ball and the blue drum from outside, then records it from
a bounded Cyberwave MuJoCo simulation while actuating the catcher joints.

Honest label (burned into the video): Cyberwave cloud sim, AUV stationary at
stored pose (their URDF sim has no hull thrust / live teleport); motion comes
from catcher rod + finger joint commands (Cyberwave's own actuators).

Usage:
  CYBERWAVE_API_KEY=... python third_person.py --out demo_run --sim-seconds 25
  CYBERWAVE_API_KEY=... python third_person.py --out demo_run --sim-seconds 25 \
      --pose -0.7,0,0.88 --fps 4
  CYBERWAVE_API_KEY=... python third_person.py --dry-run      # free, prints plan

Cost: ~0.6 credits/hour of simulation (25 s ~ 0.004 credits). The simulation is
always stopped in a finally block.
"""
from __future__ import annotations

import argparse
import io
import json
import math
import os
import subprocess
import threading
import time
from typing import Any, Optional

import numpy as np
from PIL import Image, ImageDraw

DEFAULT_ENV = "f7618036-cc87-452f-9ec4-26353d2afd85"
AUV_SLUG = "akshays-workspace/sauvc-proxy-4"
CATCHER_SLUG = "akshays-workspace/sauvc-ball-catcher-5-finger"
CHASE_SENSOR = "usb_cam3_chase"
DOWN_SENSOR = "usb_cam2_down"
CREDITS_PER_HOUR = 0.6
CAPTION = ("Cyberwave cloud sim - third-person chase cam - AUV stationary at stored pose; "
           "catcher joint actuation (rods + fingers)")

# Chase camera pose in the AUV base_link frame (verified by local MuJoCo preview).
CHASE_POS = (1.25, -1.35, 0.14)
CHASE_QUAT_XYZW = (0.55926008, 0.18862029, 0.25798130, 0.76491581)  # x, y, z, w
CHASE_FOVY = 50.0

RODS = [f"rod_{i}_joint" for i in range(1, 7)]


def log(msg: str) -> None:
    print(f"[3rd] {msg}", flush=True)


def to_rgb(frame: Any) -> Optional[np.ndarray]:
    if frame is None:
        return None
    if isinstance(frame, (bytes, bytearray, memoryview)):
        try:
            return np.asarray(Image.open(io.BytesIO(bytes(frame))).convert("RGB"))
        except Exception:  # noqa: BLE001
            return None
    if isinstance(frame, Image.Image):
        return np.asarray(frame.convert("RGB"))
    if isinstance(frame, np.ndarray):
        return frame[:, :, :3].astype(np.uint8) if frame.ndim == 3 else frame.astype(np.uint8)
    return None


def grab(twin: Any, sensor: str) -> Optional[np.ndarray]:
    cam = getattr(twin, "camera", None)
    if cam is None:
        return None
    try:
        handle = cam[sensor]
    except Exception:  # noqa: BLE001
        handle = cam
    for call in (
        lambda: handle.get_frame(format="pil", sensor_id=sensor),
        lambda: handle.get_frame(format="pil"),
        lambda: twin.get_frame(format="pil", sensor_id=sensor),
    ):
        try:
            arr = to_rgb(call())
        except Exception:  # noqa: BLE001
            continue
        if arr is not None and arr.size:
            return arr
    return None


class FramePump(threading.Thread):
    def __init__(self, twin: Any, sensor: str) -> None:
        super().__init__(daemon=True)
        self.twin = twin
        self.sensor = sensor
        self.latest: Optional[np.ndarray] = None
        self.frames = 0
        self.stop_event = threading.Event()

    def run(self) -> None:
        while not self.stop_event.is_set():
            f = grab(self.twin, self.sensor)
            if f is not None and float(f.std()) > 3.0:
                self.latest = f
                self.frames += 1
            elif f is not None and self.latest is None:
                self.latest = f
            time.sleep(0.05)

    def stop(self) -> None:
        self.stop_event.set()
        self.join(timeout=5.0)


def compose(chase: Optional[np.ndarray], down: Optional[np.ndarray], t_sec: float, status: str) -> np.ndarray:
    w, h = 960, 720
    canvas = Image.new("RGB", (w, h), (18, 18, 18))
    if chase is not None:
        canvas.paste(Image.fromarray(chase).resize((w, h), Image.LANCZOS), (0, 0))
    draw = ImageDraw.Draw(canvas)
    draw.rectangle([6, 6, 330, 30], fill=(0, 0, 0))
    draw.text((12, 11), "usb_cam3_chase (third-person, outside AUV)", fill=(255, 255, 255))
    # inset: down camera
    iw, ih = 256, 192
    x0, y0 = w - iw - 8, h - ih - 8
    if down is not None:
        canvas.paste(Image.fromarray(down).resize((iw, ih), Image.LANCZOS), (x0, y0))
    draw.rectangle([x0, y0, x0 + 180, y0 + 20], fill=(0, 0, 0))
    draw.text((x0 + 6, y0 + 4), "usb_cam2_down (inset)", fill=(255, 255, 255))
    draw.rectangle([0, h - 28, w, h], fill=(0, 0, 0))
    draw.text((10, h - 21), f"{CAPTION}  |  t={t_sec:5.1f}s  |  {status}", fill=(255, 230, 120))
    return np.asarray(canvas)


def ensure_chase_sensor(cw: Any, auv_uuid: str) -> str:
    sensors = cw.twins.list_sensors(auv_uuid)
    names = [s.get("name") for s in sensors]
    if CHASE_SENSOR in names:
        return "exists"
    cw.twins.add_sensor(
        auv_uuid, CHASE_SENSOR, "camera",
        parent_link="base_link",
        position=CHASE_POS,
        orientation=CHASE_QUAT_XYZW,
        update_rate=30,
        parameters={"fovy": CHASE_FOVY, "width": 640, "height": 480,
                    "vfov_rad": math.radians(CHASE_FOVY)},
    )
    return "added"


def main() -> int:
    global CAPTION
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--env", default=DEFAULT_ENV)
    ap.add_argument("--out", default="demo_run")
    ap.add_argument("--sim-seconds", type=int, default=25, help="simulation cap, seconds (<=300)")
    ap.add_argument("--fps", type=float, default=4.0)
    ap.add_argument("--pose", default=None, help="optional stored AUV pose x,y,z before sim start")
    ap.add_argument("--caption", default=CAPTION)
    ap.add_argument("--dry-run", action="store_true", help="print plan only (FREE)")
    args = ap.parse_args()
    CAPTION = args.caption
    if args.sim_seconds > 300:
        ap.error("--sim-seconds capped at 300 to bound spend")

    cost = CREDITS_PER_HOUR * args.sim_seconds / 3600.0
    out_mp4 = os.path.join(args.out, "cw_third_person.mp4")
    if args.dry_run:
        print(json.dumps({
            "env": args.env, "sensors": [CHASE_SENSOR, DOWN_SENSOR],
            "sim_seconds": args.sim_seconds, "fps": args.fps, "pose": args.pose,
            "actuation": "catcher rods swing -0.9/+0.9 rad, fingers close/open, thruster spin",
            "cost_estimate_credits": round(cost, 4), "output": out_mp4,
            "note": "dry run: no simulation started, no credits spent",
        }, indent=2))
        return 0

    os.makedirs(args.out, exist_ok=True)
    from cyberwave import Cyberwave

    cw = Cyberwave()
    auv = cw.twin(AUV_SLUG, environment_id=args.env)
    catcher = cw.twin(CATCHER_SLUG, environment_id=args.env)
    summary: dict = {"env": args.env, "sim_seconds": args.sim_seconds, "fps": args.fps,
                     "cost_estimate_credits": round(cost, 4), "output_mp4": out_mp4,
                     "label": args.caption}

    summary["chase_sensor"] = ensure_chase_sensor(cw, auv.uuid)
    if args.pose:
        x, y, z = (float(v) for v in args.pose.split(","))
        cw.twins.update(auv.uuid, position_x=x, position_y=y, position_z=z)
        summary["auv_pose_set"] = [x, y, z]
        log(f"stored AUV pose set to ({x}, {y}, {z})")

    w, h = 960, 720
    pumps: dict = {}
    ffmpeg = None
    frames_written = 0
    stopped = False
    started = time.monotonic()
    try:
        cw.affect("simulation", environment_id=args.env, duration=args.sim_seconds)
        log(f"simulation started (cap {args.sim_seconds}s, ~{cost:.3f} credits)")

        # wait for a real chase-camera frame
        deadline = time.monotonic() + 90.0
        first = None
        while time.monotonic() < deadline:
            f = grab(auv, CHASE_SENSOR)
            if f is not None and float(f.std()) > 3.0:
                first = f
                break
            time.sleep(0.4)
        if first is None:
            summary["error"] = "chase camera never produced a usable frame"
            return 1
        t_ready = time.monotonic()
        log("first usable chase frame received; recording")

        pumps = {CHASE_SENSOR: FramePump(auv, CHASE_SENSOR), DOWN_SENSOR: FramePump(auv, DOWN_SENSOR)}
        pumps[CHASE_SENSOR].latest = first
        for p in pumps.values():
            p.start()

        ffmpeg = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", f"{w}x{h}", "-r", str(args.fps), "-i", "-",
             "-c:v", "libx264", "-pix_fmt", "yuv420p", "-movflags", "+faststart", out_mp4],
            stdin=subprocess.PIPE,
        )

        def joints() -> dict:
            try:
                return {k: round(float(v), 4) for k, v in dict(catcher.get_joints()).items()}
            except Exception as exc:  # noqa: BLE001
                return {"error": f"{type(exc).__name__}: {exc}"}

        summary["joints_before"] = joints()

        def set_rods(value: float) -> None:
            for j in RODS:
                catcher.joints.set(j, value, degrees=False)

        def set_finger(value: float) -> None:
            catcher.joints.set("finger_1_joint", value, degrees=False)

        # Actuation cycle keyed on elapsed recording time.
        # 0-2 s: idle at rest; then alternating rod swing + finger close/open.
        schedule = [
            (1.5, "rods_down", lambda: (set_rods(-0.9), set_finger(0.7))),
            (4.5, "rods_up", lambda: (set_rods(0.9), set_finger(-0.05))),
            (7.5, "rods_rest", lambda: (set_rods(0.0), set_finger(0.0))),
            (10.5, "rods_down", lambda: (set_rods(-0.9), set_finger(0.7))),
            (13.5, "rods_up", lambda: (set_rods(0.9), set_finger(-0.05))),
            (16.5, "rods_rest", lambda: (set_rods(0.0), set_finger(0.0))),
        ]
        done = [False] * len(schedule)
        events: list = []
        record_seconds = max(1.0, args.sim_seconds - (t_ready - started))
        frame_dt = 1.0 / args.fps
        next_t = 0.0
        snapshots = 0
        snap_first = True
        mid_at = max(1, int(record_seconds * args.fps) // 2)
        snap_mid = True
        status = "catcher: idle"
        while True:
            elapsed = time.monotonic() - t_ready
            if elapsed >= record_seconds:
                break
            for idx, (at, name, fn) in enumerate(schedule):
                if not done[idx] and elapsed >= at:
                    done[idx] = True
                    try:
                        fn()
                        events.append({"t": round(elapsed, 2), "action": name, "ok": True})
                        log(f"t={elapsed:.1f}s {name}")
                    except Exception as exc:  # noqa: BLE001
                        events.append({"t": round(elapsed, 2), "action": name, "ok": False,
                                       "error": f"{type(exc).__name__}: {exc}"})
                        log(f"t={elapsed:.1f}s {name} FAILED: {exc}")
                    status = f"catcher: {name.replace('_', ' ')}"
            if elapsed >= next_t:
                chase = pumps[CHASE_SENSOR].latest
                down = pumps[DOWN_SENSOR].latest
                frame = compose(chase, down, elapsed, status)
                assert ffmpeg.stdin is not None
                ffmpeg.stdin.write(frame.tobytes())
                frames_written += 1
                both = chase is not None and down is not None
                if both and ((snap_first) or (snap_mid and frames_written >= mid_at)):
                    if snap_first:
                        snap_first = False
                    else:
                        snap_mid = False
                    Image.fromarray(frame).save(os.path.join(args.out, f"cw_third_{snapshots:02d}.png"))
                    snapshots += 1
                next_t += frame_dt
            time.sleep(0.04)

        summary["joints_after"] = joints()
        summary["events"] = events
        summary["sensor_frames_received"] = {s: pumps[s].frames for s in pumps}
        assert ffmpeg.stdin is not None
        ffmpeg.stdin.close()
        ffmpeg.wait(timeout=60)
        summary.update({
            "ok": frames_written > 0 and os.path.exists(out_mp4),
            "frames_written": frames_written,
            "video_seconds": round(frames_written / args.fps, 2),
            "bytes": os.path.getsize(out_mp4) if os.path.exists(out_mp4) else 0,
        })
        log(f"wrote {out_mp4} ({frames_written} frames, {summary['video_seconds']}s, {summary['bytes']} bytes)")
        return 0 if summary.get("ok") else 1
    finally:
        for p in pumps.values():
            try:
                p.stop()
            except Exception:  # noqa: BLE001
                pass
        if ffmpeg is not None and ffmpeg.poll() is None:
            try:
                if ffmpeg.stdin:
                    ffmpeg.stdin.close()
            except Exception:  # noqa: BLE001
                pass
            ffmpeg.terminate()
        try:
            active = cw.environments.simulations.get_active(args.env)
            if active is not None and getattr(active, "status", None) == "running":
                active.stop()
                stopped = True
                log("simulation stopped")
        except Exception as exc:  # noqa: BLE001
            log(f"could not stop simulation: {type(exc).__name__}: {exc}")
        summary["simulation_stopped"] = stopped
        summary["wall_seconds"] = round(time.monotonic() - started, 1)
        with open(os.path.join(args.out, "cw_third_person_summary.json"), "w") as fh:
            json.dump(summary, fh, indent=2)
        log(json.dumps(summary, indent=2))


if __name__ == "__main__":
    raise SystemExit(main())
