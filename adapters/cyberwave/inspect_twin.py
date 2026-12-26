"""Print what a real Cyberwave twin actually exposes.

Free: reads the universal schema and joint/sensor declarations. Does not
start a simulation and spends no credits. Use the output to confirm the
command surface before pointing the bridge at the twin.

    export CYBERWAVE_API_KEY=...
    python inspect_twin.py --twin <uuid-or-slug>
"""
from __future__ import annotations

import argparse
import json
import sys


def _safe(fn, *args, **kwargs):
    try:
        return fn(*args, **kwargs)
    except Exception as exc:  # noqa: BLE001 - inspection must not crash
        return f"<error: {type(exc).__name__}: {exc}>"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--twin", required=True, help="twin UUID or catalog slug")
    parser.add_argument("--environment", default=None, help="environment UUID")
    args = parser.parse_args()

    from cyberwave import Cyberwave

    cw = Cyberwave()
    twin = (
        cw.twin(args.twin, environment_id=args.environment)
        if args.environment
        else cw.twin(args.twin)
    )

    report = {
        "uuid": _safe(lambda: twin.uuid),
        "slug": _safe(lambda: twin.slug),
        "name": _safe(lambda: twin.name),
        "controllable_joints": _safe(twin.get_controllable_joint_names),
        "has_locomotion": _safe(lambda: getattr(twin, "locomotion", None) is not None),
        "has_commands": _safe(lambda: getattr(twin, "commands", None) is not None),
        "describe": _safe(lambda: twin.describe()),
        "schema": _safe(lambda: twin.get_schema()),
    }
    json.dump(report, sys.stdout, indent=2, default=str)
    sys.stdout.write("\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
