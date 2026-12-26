#!/usr/bin/env python3
"""Record a bounded Cyberwave cloud-simulation clip to MP4.

Cyberwave has no server-side "record" button in the SDK, so this script records
the two declared camera streams from a running simulation and encodes them
side by side with ffmpeg.

What it records (honest label burned into the video):
  left  = usb_cam2_down   (looks straight down from the AUV)
  right = usb_cam1_forward (looks +X out of the AUV nose)
  The AUV is held at its STORED twin pose (fixed_base=True). It does NOT fly:
  Cyberwave's custom-URDF sim has no hull thrust and ignores mid-sim pose
  updates (see README.md). Catcher finger joints CAN be commanded, so the
  clip optionally shows a close/open actuation cycle.

Usage:
  CYBERWAVE_API_KEY=... python record_sim.py --out demo_run --sim-seconds 20
  CYBERWAVE_API_KEY=... python record_sim.py --out demo_run --sim-seconds 20 \
      --pose -0.7,0,0.88 --actuate
  CYBERWAVE_API_KEY=... python record_sim.py --dry-run      # free, prints plan

Cost: ~0.6 credits/hour of simulation (0.01 credits/min). 20 s ~ 0.003 credits.
The simulation is always stopped in a finally block.
"""
from __future__ import annotations

import argparse
import io
import json
import os
import subprocess
import sys
import threading
import time
from typing import Any, Optional

import numpy as np
from PIL import Image, ImageDraw

DEFAULT_ENV = "f7618036-cc87-452f-9ec4-26353d2afd85"
AUV_SLUG = "akshays-workspace/sauvc-proxy-4"
CATCHER_SLUG = "akshays-workspace/sauvc-ball-catcher-5-finger"
SENSORS = (("usb_cam2_down", "usb_cam2_down (down)"), ("usb_cam1_forward", "usb_cam1_forward (forward)"))
CREDITS_PER_HOUR = 0.6


def log(msg: str) -> None:
    print(f"[record] {msg}", flush=True)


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
    handle = None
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
    """Polls one camera sensor in the background so both streams are fetched
    concurrently (each REST frame call takes ~0.5 s; sequential polling halves
    the achievable capture rate)."""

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


def tile_pair(left: Optional[np.ndarray], right: Optional[np.ndarray], size: tuple[int, int],
              caption: str, t_sec: float, status: str) -> np.ndarray:
    w, h = size
    canvas = Image.new("RGB", (w * 2, h), (20, 20, 20))
    for i, frame in enumerate((left, right)):
        if frame is not None:
            img = Image.fromarray(frame).resize((w, h), Image.BILINEAR)
            canvas.paste(img, (i * w, 0))
        draw = ImageDraw.Draw(canvas)
        label = SENSORS[i][1]
        draw.rectangle([i * w + 6, 6, i * w + 6 + 9 * len(label) + 12, 28], fill=(0, 0, 0))
        draw.text((i * w + 12, 10), label, fill=(255, 255, 255))
    draw = ImageDraw.Draw(canvas)
    draw.rectangle([0, h - 26, w * 2, h], fill=(0, 0, 0))
    draw.text((10, h - 20), f"{caption}  |  t={t_sec:5.1f}s  |  {status}", fill=(255, 230, 120))
    return np.asarray(canvas)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--env", default=DEFAULT_ENV)
    ap.add_argument("--out", default="demo_run", help="output directory (frames, mp4, summary json)")
    ap.add_argument("--sim-seconds", type=int, default=20, help="simulation cap, seconds (<=300)")
    ap.add_argument("--fps", type=float, default=6.0, help="capture rate of the encoded video")
    ap.add_argument("--pose", default=None, help="optional stored AUV pose x,y,z set BEFORE sim start")
    ap.add_argument("--actuate", action="store_true",
                    help="close the catcher fingers mid-clip, then open them (joint commands work in-sim)")
    ap.add_argument("--caption", default="Cyberwave cloud sim - AUV at stored pose (no thrust); joint actuation only")
    ap.add_argument("--dry-run", action="store_true", help="print the plan; start nothing (FREE)")
    args = ap.parse_args()
    if args.sim_seconds > 300:
        ap.error("--sim-seconds capped at 300 to bound spend")

    os.makedirs(args.out, exist_ok=True)
    cost = CREDITS_PER_HOUR * args.sim_seconds / 3600.0
    if args.dry_run:
        print(json.dumps({
            "env": args.env, "sensors": [s for s, _ in SENSORS], "sim_seconds": args.sim_seconds,
            "fps": args.fps, "pose": args.pose, "actuate": args.actuate,
            "cost_estimate_credits": round(cost, 4), "output": os.path.join(args.out, "cw_clip.mp4"),
            "note": "dry run: no simulation started, no credits spent",
        }, indent=2))
        return 0

    from cyberwave import Cyberwave

    cw = Cyberwave()
    auv = cw.twin(AUV_SLUG, environment_id=args.env)
    catcher = cw.twin(CATCHER_SLUG, environment_id=args.env)

    if args.pose:
        x, y, z = (float(v) for v in args.pose.split(","))
        cw.twins.update(auv.uuid, position_x=x, position_y=y, position_z=z)
        log(f"stored AUV pose set to ({x}, {y}, {z}) before sim start")

    out_mp4 = os.path.join(args.out, "cw_clip.mp4")
    w, h = 640, 480
    summary: dict = {
        "env": args.env, "sim_seconds": args.sim_seconds, "fps": args.fps,
        "cost_estimate_credits": round(cost, 4), "actuate": args.actuate,
        "label": ("Cyberwave cloud sim recording: cameras + catcher joint actuation. "
                  "AUV is held at its stored pose; no hull propulsion in this sim."),
    }
    ffmpeg = None
    pumps: dict = {}
    frames_written = 0
    started = time.monotonic()
    stopped = False
    try:
        cw.affect("simulation", environment_id=args.env, duration=args.sim_seconds)
        log(f"simulation started (cap {args.sim_seconds}s, ~{cost:.3f} credits)")

        # wait for a real (non-placeholder) down-camera frame
        deadline = time.monotonic() + 90.0
        first_down = None
        while time.monotonic() < deadline:
            f = grab(auv, SENSORS[0][0])
            if f is not None and float(f.std()) > 3.0:
                first_down = f
                break
            time.sleep(0.4)
        if first_down is None:
            summary["error"] = "down camera never produced a usable frame"
            return 1
        t_ready = time.monotonic()
        log("first usable frame received; recording")

        ffmpeg = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", f"{w * 2}x{h}", "-r", str(args.fps), "-i", "-",
             "-c:v", "libx264", "-pix_fmt", "yuv420p", "-movflags", "+faststart", out_mp4],
            stdin=subprocess.PIPE,
        )

        pumps = {sensor: FramePump(auv, sensor) for sensor, _ in SENSORS}
        pumps[SENSORS[0][0]].latest = first_down
        for pump in pumps.values():
            pump.start()
        close_sent = False
        open_sent = False
        record_seconds = max(1.0, args.sim_seconds - (t_ready - started))
        frame_dt = 1.0 / args.fps
        next_t = 0.0
        snapshots = 0
        snap_first = True
        mid_at = max(1, int(record_seconds * args.fps) // 2)
        snap_mid = True
        while True:
            elapsed = time.monotonic() - t_ready
            if elapsed >= record_seconds:
                break
            last = {sensor: pumps[sensor].latest for sensor, _ in SENSORS}
            status = "idle"
            if args.actuate:
                if not close_sent and elapsed >= 2.0:
                    try:
                        catcher.joints.set("finger_1_joint", -0.05, degrees=False)
                        close_sent = True
                        log("catcher: closing fingers (finger_1_joint=-0.05)")
                    except Exception as exc:  # noqa: BLE001
                        status = f"finger command error: {exc}"
                elif close_sent and not open_sent and elapsed >= 6.0:
                    try:
                        catcher.joints.set("finger_1_joint", 0.70, degrees=False)
                        open_sent = True
                        log("catcher: opening fingers (finger_1_joint=0.70)")
                    except Exception as exc:  # noqa: BLE001
                        status = f"finger command error: {exc}"
                if elapsed < 2.0:
                    status = "catcher: idle"
                elif elapsed < 6.0:
                    status = "catcher: closing fingers"
                else:
                    status = "catcher: open"
            if elapsed >= next_t:
                frame = tile_pair(last[SENSORS[0][0]], last[SENSORS[1][0]], (w, h),
                                  args.caption, elapsed, status)
                assert ffmpeg.stdin is not None
                ffmpeg.stdin.write(frame.tobytes())
                frames_written += 1
                both = last[SENSORS[0][0]] is not None and last[SENSORS[1][0]] is not None
                if both and ((snap_first and elapsed >= 0.0) or (snap_mid and frames_written >= mid_at)):
                    if snap_first:
                        snap_first = False
                    else:
                        snap_mid = False
                    Image.fromarray(frame).save(os.path.join(args.out, f"cw_frame_{snapshots:02d}.png"))
                    snapshots += 1
                next_t += frame_dt
            time.sleep(0.05)

        for pump in pumps.values():
            pump.stop()
        summary["sensor_frames_received"] = {sensor: pumps[sensor].frames for sensor, _ in SENSORS}
        assert ffmpeg.stdin is not None
        ffmpeg.stdin.close()
        ffmpeg.wait(timeout=60)
        summary.update({
            "ok": frames_written > 0 and os.path.exists(out_mp4),
            "frames_written": frames_written,
            "video_seconds": round(frames_written / args.fps, 2),
            "output_mp4": out_mp4,
            "bytes": os.path.getsize(out_mp4) if os.path.exists(out_mp4) else 0,
        })
        log(f"wrote {out_mp4} ({frames_written} frames, {summary['video_seconds']}s, {summary['bytes']} bytes)")
        return 0 if summary.get("ok") else 1
    finally:
        for pump in pumps.values():
            try:
                pump.stop()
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
        summary.pop("_opened", None)
        summary["wall_seconds"] = round(time.monotonic() - started, 1)
        with open(os.path.join(args.out, "cw_clip_summary.json"), "w") as fh:
            json.dump(summary, fh, indent=2)
        log(json.dumps(summary, indent=2))


if __name__ == "__main__":
    raise SystemExit(main())
