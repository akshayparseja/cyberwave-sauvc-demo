#!/usr/bin/env python3
"""Cyberwave in-sim verification for the SAUVC environment (final version).

What Cyberwave can and cannot do for this custom-URDF AUV (established
2026-12-18..21, see adapters/cyberwave/README.md):

  CAN
    - run a cloud MuJoCo simulation of the environment
    - stream the declared cameras (usb_cam1_forward, usb_cam2_down)
    - hold the AUV at the twin's STORED pose (fixed_base=True; no gravity fall)
    - declare actuator/position actuators on joints (catcher, thruster joints)

  CANNOT
    - apply thrust to the hull (URDF->MJCF gives joint torque only)
    - move a twin mid-simulation (twins.update_state changes the stored state,
      the running MuJoCo body does not move)
    - expose the golf ball's pose over the SDK

So this script does NOT pretend to pick-and-place. It starts a short bounded
simulation and verifies, with raw evidence:

  1. usb_cam2_down produces frames; the ball detector finds the ball
  2. usb_cam1_forward produces frames (saved; aim verified from the export)
  3. a catcher finger joint and an AUV thruster joint accept a command and
     report the new position back (joint command round-trip)
  4. the simulation is stopped at the end (never left billing)

Usage:
  CYBERWAVE_API_KEY=... python sauvc_demo.py                 # FREE dry run
  CYBERWAVE_API_KEY=... python sauvc_demo.py --execute --sim-seconds 60 --out demo_run

Cost: ~0.6 credits/hour of simulation. 60 s ~ 0.01 credits; capped at 300 s.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from typing import Any, Optional

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..", "..", "examples", "ball-catcher")))
from detect import detect_ball  # noqa: E402
from detect_drum import detect_blue_drum  # noqa: E402

DEFAULT_ENV = "f7618036-cc87-452f-9ec4-26353d2afd85"
AUV_SLUG = "akshays-workspace/sauvc-proxy-4"
CATCHER_SLUG = "akshays-workspace/sauvc-ball-catcher-5-finger"
SENSOR_DOWN = "usb_cam2_down"
SENSOR_FWD = "usb_cam1_forward"
CREDITS_PER_HOUR = 0.6

# World layout after the 2026-12-20 +1.0 m lift of the course (pool floor top
# is now the Cyberwave ground plane at z = 0).
FLOOR_Z = 0.0
BALL_Z_REST = 0.021335
CAM_OFFSET = np.array([0.10, 0.0, -0.46])   # usb_cam2_down in the AUV base frame
CAM_FOVY_DEG = 45.0


def log(msg: str) -> None:
    print(f"[sauvc] {msg}", flush=True)


def rot_z(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def yaw_from_quat(w: float, x: float, y: float, z: float) -> float:
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class CyberwaveVerify:
    def __init__(self, env: str, out: Optional[str]) -> None:
        from cyberwave import Cyberwave

        self.cw = Cyberwave()
        self.env = env
        self.out = out
        if out:
            os.makedirs(out, exist_ok=True)
        self.auv = self.cw.twin(AUV_SLUG, environment_id=env)
        self.catcher = self.cw.twin(CATCHER_SLUG, environment_id=env)
        self.saved = 0
        self.t0 = time.time()

    # ---- helpers --------------------------------------------------------
    def auv_pose(self) -> dict:
        d = self.cw.twins.get_raw(self.auv.uuid).model_dump()
        return {
            "x": float(d.get("position_x", 0.0)), "y": float(d.get("position_y", 0.0)),
            "z": float(d.get("position_z", 0.0)),
            "yaw": yaw_from_quat(float(d.get("rotation_w", 1.0)), float(d.get("rotation_x", 0.0)),
                                 float(d.get("rotation_y", 0.0)), float(d.get("rotation_z", 0.0))),
        }

    def _camera_handle(self, sensor: str) -> Any:
        cam = getattr(self.auv, "camera", None)
        for getter in (lambda: cam(sensor), lambda: cam[sensor], lambda: getattr(cam, sensor)):
            try:
                obj = getter()
                if obj is not None:
                    return obj
            except Exception:  # noqa: BLE001
                pass
        return None

    def grab_frame(self, sensor: str) -> Optional[np.ndarray]:
        obj = self._camera_handle(sensor)
        if obj is None:
            return None
        for call in (lambda: obj.get_frame(format="pil"), lambda: obj.get_frame()):
            try:
                frame = call()
            except Exception:  # noqa: BLE001
                continue
            if frame is not None:
                return self._to_rgb(frame)
        return None

    @staticmethod
    def _to_rgb(frame: Any) -> np.ndarray:
        if isinstance(frame, (bytes, bytearray, memoryview)):
            import io
            return np.asarray(Image.open(io.BytesIO(bytes(frame))).convert("RGB"))
        if isinstance(frame, np.ndarray):
            arr = frame
            if arr.ndim == 3 and arr.shape[2] >= 3:
                return arr[:, :, :3].astype(np.uint8)
            return arr.astype(np.uint8)
        img = frame.convert("RGB") if hasattr(frame, "convert") else frame
        return np.asarray(img, dtype=np.uint8)

    def save_frame(self, img: np.ndarray, name: str) -> None:
        self.saved += 1
        if self.out:
            Image.fromarray(img).save(os.path.join(self.out, f"cw_{self.saved:02d}_{name}.png"))

    def wait_frame(self, sensor: str, timeout_s: float) -> Optional[np.ndarray]:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            frame = self.grab_frame(sensor)
            if frame is not None:
                return frame
            time.sleep(0.25)
        return None

    def pixel_to_plane(self, u: float, v: float, plane_z: float, pose: dict, width: int, height: int) -> np.ndarray:
        yaw = pose["yaw"]
        auv_pos = np.array([pose["x"], pose["y"], pose["z"]])
        cam_pos = auv_pos + rot_z(yaw) @ CAM_OFFSET
        x_axis = rot_z(yaw) @ np.array([0.0, -1.0, 0.0])   # image right
        y_axis = rot_z(yaw) @ np.array([1.0, 0.0, 0.0])    # image up = bow
        z_axis = np.array([0.0, 0.0, 1.0])
        tan_half = math.tan(math.radians(CAM_FOVY_DEG) / 2.0)
        aspect = width / height
        direction = -z_axis + x_axis * (2 * u - 1) * tan_half * aspect + y_axis * (1 - 2 * v) * tan_half
        s = (plane_z - cam_pos[2]) / direction[2]
        return cam_pos + direction * s

    def joint_snapshot(self, twin: Any) -> dict:
        try:
            view = twin.get_joints()
            return {k: round(float(v), 5) for k, v in dict(view).items()}
        except Exception as exc:  # noqa: BLE001
            return {"error": f"{type(exc).__name__}: {exc}"}

    # ---- FREE inspection -------------------------------------------------
    def inspect(self) -> dict:
        info: dict = {"env": self.env, "auv_uuid": getattr(self.auv, "uuid", None),
                      "catcher_uuid": getattr(self.catcher, "uuid", None)}
        info["twins"] = [getattr(t, "name", "?") for t in self.cw.environments.get_twins(self.env)]
        try:
            info["auv_joints"] = list(self.auv.joints.list())
        except Exception as exc:  # noqa: BLE001
            info["auv_joints_error"] = f"{type(exc).__name__}: {exc}"
        try:
            info["catcher_joints"] = list(self.catcher.joints.list())
        except Exception as exc:  # noqa: BLE001
            info["catcher_joints_error"] = f"{type(exc).__name__}: {exc}"
        try:
            cam = getattr(self.auv, "camera", None)
            if cam is not None and hasattr(cam, "describe"):
                info["cameras"] = cam.describe()
        except Exception as exc:  # noqa: BLE001
            info["cameras_error"] = f"{type(exc).__name__}: {exc}"
        info["auv_pose"] = self.auv_pose()
        return info

    # ---- in-sim verification ---------------------------------------------
    def run(self, sim_seconds: int) -> dict:
        result: dict = {
            "mode": "in-sim verification (no kinematic teleports: not honoured by Cyberwave)",
            "ok": False, "steps": {},
            "label": ("Cyberwave cloud sim: cameras + joint command round-trip. "
                      "The full autonomous SAUVC pick-and-place runs in a separate "
                      "local MuJoCo setup (not included in this public repo)."),
            "cost_estimate_credits": round(CREDITS_PER_HOUR * sim_seconds / 3600.0, 4),
        }

        # 1. first REAL frame from the down camera. Right after the sim starts
        # the camera can return a solid-colour placeholder (std 0) for a moment;
        # wait for a frame with actual content.
        frame = None
        deadline = time.monotonic() + 90.0
        while time.monotonic() < deadline:
            candidate = self.wait_frame(SENSOR_DOWN, timeout_s=5.0)
            if candidate is not None and float(candidate.std()) > 3.0:
                frame = candidate
                break
            time.sleep(0.5)
        if frame is None:
            result["error"] = f"{SENSOR_DOWN} returned no usable frame from the running simulation"
            return result
        h, w = frame.shape[:2]
        self.save_frame(frame, "down_start")
        pose = self.auv_pose()
        det = detect_ball(frame)
        dd = detect_blue_drum(frame)
        ball_step: dict = {"found": bool(det.found), "u": round(det.u, 4), "v": round(det.v, 4),
                           "confidence": round(det.confidence, 3)}
        if det.found:
            est = self.pixel_to_plane(det.u, det.v, BALL_Z_REST, pose, w, h)
            ball_step["estimated_xy"] = [round(float(est[0]), 3), round(float(est[1]), 3)]
        result["steps"]["down_camera"] = {"shape": [h, w, 3], "pose": pose, "ball": ball_step,
                                          "blue_drum": {"found": bool(dd.found), "u": round(dd.u, 3),
                                                        "v": round(dd.v, 3), "coverage": round(dd.coverage, 3)}}

        # 2. forward camera frame (saved as evidence; may be dark looking over the pool wall)
        fwd = self.wait_frame(SENSOR_FWD, timeout_s=10.0)
        if fwd is not None:
            self.save_frame(fwd, "forward")
            result["steps"]["forward_camera"] = {"shape": list(fwd.shape), "mean_rgb": [round(float(x), 1) for x in fwd.reshape(-1, 3).mean(axis=0)]}
        else:
            result["steps"]["forward_camera"] = {"error": "no frame"}

        # 3. joint command round-trip (controller policy may take a few seconds to settle)
        time.sleep(6.0)
        result["steps"]["catcher_joints_before"] = self.joint_snapshot(self.catcher)
        result["steps"]["auv_joints_before"] = self.joint_snapshot(self.auv)
        try:
            self.catcher.joints.set("finger_1_joint", -0.05, degrees=False)
            result["steps"]["finger_set"] = "sent finger_1_joint=-0.05 rad"
        except Exception as exc:  # noqa: BLE001
            result["steps"]["finger_set"] = f"ERROR {type(exc).__name__}: {exc}"
        try:
            self.auv.joints.set("thruster_f_top_joint", 1.0, degrees=False)
            result["steps"]["thruster_set"] = "sent thruster_f_top_joint=1.0 rad"
        except Exception as exc:  # noqa: BLE001
            result["steps"]["thruster_set"] = f"ERROR {type(exc).__name__}: {exc}"
        time.sleep(2.5)
        result["steps"]["catcher_joints_after"] = self.joint_snapshot(self.catcher)
        result["steps"]["auv_joints_after"] = self.joint_snapshot(self.auv)

        def moved(before: dict, after: dict, key: str) -> Optional[bool]:
            if key in before and key in after and isinstance(before[key], (int, float)) and isinstance(after[key], (int, float)):
                return abs(after[key] - before[key]) > 0.01
            return None

        finger_moved = moved(result["steps"]["catcher_joints_before"], result["steps"]["catcher_joints_after"], "finger_1_joint")
        thruster_moved = moved(result["steps"]["auv_joints_before"], result["steps"]["auv_joints_after"], "thruster_f_top_joint")
        result["steps"]["joint_command_roundtrip"] = {"finger_1_joint_moved": finger_moved,
                                                       "thruster_f_top_joint_moved": thruster_moved}

        # 4. final down frame (for the record)
        frame2 = self.wait_frame(SENSOR_DOWN, timeout_s=5.0)
        if frame2 is not None:
            self.save_frame(frame2, "down_end")

        result["ok"] = bool(det.found)
        return result

    def finish(self, result: dict) -> None:
        if self.out:
            with open(os.path.join(self.out, "cw_demo_summary.json"), "w") as fh:
                json.dump(result, fh, indent=2)
        log(json.dumps(result, indent=2))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--env", default=DEFAULT_ENV, help="environment uuid")
    ap.add_argument("--out", default=None, help="directory for frames/summary")
    ap.add_argument("--dry-run", action="store_true", help="inspect twins/joints/cameras only; starts nothing (FREE)")
    ap.add_argument("--execute", action="store_true", help="start a billable simulation and run the in-sim verification")
    ap.add_argument("--sim-seconds", type=int, default=60, help="simulation duration cap, seconds (<=300)")
    args = ap.parse_args()
    if args.execute and args.dry_run:
        ap.error("choose either --dry-run or --execute")
    if not args.execute and not args.dry_run:
        args.dry_run = True

    demo = CyberwaveVerify(args.env, args.out)
    if args.dry_run:
        print(json.dumps(demo.inspect(), indent=2, default=str))
        print("\nDry run only: no simulation started, no credits spent.")
        print(f"--execute would start a simulation of at most {args.sim_seconds}s "
              f"(~{CREDITS_PER_HOUR * args.sim_seconds / 3600.0:.3f} credits at {CREDITS_PER_HOUR} cr/hr).")
        return 0

    if args.sim_seconds > 300:
        ap.error("--sim-seconds capped at 300 to bound spend")
    log(f"starting simulation: duration {args.sim_seconds}s, estimated "
        f"{CREDITS_PER_HOUR * args.sim_seconds / 3600.0:.3f} credits")
    result: dict = {}
    try:
        demo.cw.affect("simulation", environment_id=args.env, duration=args.sim_seconds)
        result = demo.run(args.sim_seconds)
    finally:
        try:
            active = demo.cw.environments.simulations.get_active(args.env)
            if active is not None and getattr(active, "status", None) == "running":
                active.stop()
                log("simulation stopped")
        except Exception as exc:  # noqa: BLE001
            log(f"could not stop simulation: {type(exc).__name__}: {exc}")
    demo.finish(result)
    return 0 if result.get("ok") else 1


if __name__ == "__main__":
    raise SystemExit(main())
