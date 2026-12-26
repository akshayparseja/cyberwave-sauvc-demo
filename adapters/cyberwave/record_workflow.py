#!/usr/bin/env python3
"""Record the SAUVC partial Cyberwave workflow run from the third-person camera.

Starts the environment simulation (so the client is in simulation mode and the
camera streams), triggers the workflow, records `usb_cam3_chase` while the
workflow executes (VLM detection -> catcher close pose -> wait -> open/rest
pose -> alerts), then stops the simulation.

Honest label: AUV stationary at stored pose; only the catcher joints move.

Usage:
  CYBERWAVE_API_KEY=... python record_workflow.py --out demo_run --sim-seconds 60
  CYBERWAVE_API_KEY=... python record_workflow.py --dry-run      # free plan

Cost: simulation ~0.6 credits/hour (60 s ~ 0.01 credits) + one VLM call.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import time
from typing import Any

import numpy as np
from PIL import Image, ImageDraw

from third_person import CHASE_SENSOR, DOWN_SENSOR, FramePump, grab

DEFAULT_ENV = "f7618036-cc87-452f-9ec4-26353d2afd85"
WORKFLOW = "55512f98-f73b-4142-90e1-5b75ba5407f0"
CATCHER_SLUG = "akshays-workspace/sauvc-ball-catcher-5-finger"
AUV_SLUG = "akshays-workspace/sauvc-proxy-4"
CAPTION = ("Cyberwave cloud sim + SAUVC partial workflow - AUV stationary (no thrust); "
           "catcher joints actuate after VLM detection")


def log(msg: str) -> None:
    print(f"[wfrec] {msg}", flush=True)


def compose(chase: Any, down: Any, t: float, status: str, joints: str) -> np.ndarray:
    w, h = 960, 720
    canvas = Image.new("RGB", (w, h), (18, 18, 18))
    if chase is not None:
        canvas.paste(Image.fromarray(chase).resize((w, h), Image.LANCZOS), (0, 0))
    draw = ImageDraw.Draw(canvas)
    draw.rectangle([6, 6, 360, 30], fill=(0, 0, 0))
    draw.text((12, 11), "usb_cam3_chase (third-person, outside AUV)", fill=(255, 255, 255))
    iw, ih = 256, 192
    x0, y0 = w - iw - 8, h - ih - 8
    if down is not None:
        canvas.paste(Image.fromarray(down).resize((iw, ih), Image.LANCZOS), (x0, y0))
    draw.rectangle([x0, y0, x0 + 180, y0 + 20], fill=(0, 0, 0))
    draw.text((x0 + 6, y0 + 4), "usb_cam2_down (inset)", fill=(255, 255, 255))
    draw.rectangle([0, h - 46, w, h], fill=(0, 0, 0))
    draw.text((10, h - 40), f"{CAPTION}  |  t={t:5.1f}s  |  workflow: {status}", fill=(255, 230, 120))
    draw.text((10, h - 20), f"catcher joints: {joints}", fill=(180, 230, 255))
    return np.asarray(canvas)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--env", default=DEFAULT_ENV)
    ap.add_argument("--workflow", default=WORKFLOW)
    ap.add_argument("--out", default="demo_run")
    ap.add_argument("--sim-seconds", type=int, default=60, help="simulation cap, seconds (<=300)")
    ap.add_argument("--fps", type=float, default=2.0)
    ap.add_argument("--caption", default=CAPTION)
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()
    if args.sim_seconds > 300:
        ap.error("--sim-seconds capped at 300 to bound spend")
    cost = 0.6 * args.sim_seconds / 3600.0
    out_mp4 = os.path.join(args.out, "cw_workflow_run.mp4")
    if args.dry_run:
        print(json.dumps({
            "env": args.env, "workflow": args.workflow, "sim_seconds": args.sim_seconds,
            "fps": args.fps, "cost_estimate_credits": round(cost, 4), "output": out_mp4,
            "note": "dry run: nothing started, no credits spent",
        }, indent=2))
        return 0

    os.makedirs(args.out, exist_ok=True)
    from cyberwave import Cyberwave

    cw = Cyberwave()
    auv = cw.twin(AUV_SLUG, environment_id=args.env)
    catcher = cw.twin(CATCHER_SLUG, environment_id=args.env)
    summary: dict = {"env": args.env, "workflow": args.workflow, "sim_seconds": args.sim_seconds,
                     "cost_estimate_credits": round(cost, 4), "output_mp4": out_mp4,
                     "label": args.caption}
    w, h = 960, 720
    pumps: dict = {}
    ffmpeg = None
    frames_written = 0
    stopped = False
    started = time.monotonic()
    try:
        cw.affect("simulation", environment_id=args.env, duration=args.sim_seconds)
        log(f"simulation started (cap {args.sim_seconds}s, ~{cost:.3f} credits)")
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
        log("first chase frame received; triggering workflow")
        run = cw.workflows.trigger(args.workflow)
        summary["run_uuid"] = run.uuid
        log(f"workflow run {run.uuid}")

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

        t0 = time.monotonic()
        next_t = 0.0
        run_status = "running"
        run_done_at = None
        joint_trace = []
        snapshots = 0
        frame_dt = 1.0 / args.fps
        while True:
            elapsed = time.monotonic() - t0
            if elapsed > args.sim_seconds - 3:
                break
            try:
                run_status = cw.workflow_runs.get(run.uuid).status
            except Exception:  # noqa: BLE001
                pass
            if run_status in ("success", "error", "failed", "canceled") and run_done_at is None:
                run_done_at = elapsed
                log(f"workflow {run_status} at t={elapsed:.1f}s; recording 4s more")
            if run_done_at is not None and elapsed - run_done_at >= 4.0:
                break
            try:
                j = {k: float(v) for k, v in dict(catcher.get_joints()).items()}
                joint_trace.append({"t": round(elapsed, 2), "finger_1": round(j.get("finger_1_joint", 0.0), 3),
                                    "rod_1": round(j.get("rod_1_joint", 0.0), 3)})
                jtxt = (f"finger_1={j.get('finger_1_joint', 0.0):+.2f}  "
                        f"rod_1={j.get('rod_1_joint', 0.0):+.2f}  "
                        f"rod_2={j.get('rod_2_joint', 0.0):+.2f}")
            except Exception:  # noqa: BLE001
                jtxt = "n/a"
            if elapsed >= next_t:
                frame = compose(pumps[CHASE_SENSOR].latest, pumps[DOWN_SENSOR].latest, elapsed,
                                run_status, jtxt)
                assert ffmpeg.stdin is not None
                ffmpeg.stdin.write(frame.tobytes())
                frames_written += 1
                if frames_written in (1, 4, 8, 12, 16):
                    Image.fromarray(frame).save(os.path.join(args.out, f"cw_wf_{snapshots:02d}.png"))
                    snapshots += 1
                next_t += frame_dt
            time.sleep(0.08)

        summary["run_status"] = run_status
        summary["joint_trace"] = joint_trace[::3]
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
        with open(os.path.join(args.out, "cw_workflow_clip_summary.json"), "w") as fh:
            json.dump(summary, fh, indent=2)
        log(json.dumps(summary, indent=2))


if __name__ == "__main__":
    raise SystemExit(main())
