# Cyberwave cloud-sim demo (`adapters/cyberwave`)

Scripts, evidence and notes from using Cyberwave's cloud MuJoCo simulation for the
SAUVC AUV scenario (Cohort 3).

## Environment

- Environment UUID: `f7618036-cc87-452f-9ec4-26353d2afd85` (`sauvc proxy Environment`)
- AUV twin: `ca4e5e73-90f4-4d50-8815-55e689e48106` (`akshays-workspace/sauvc-proxy-4`), stored pose `(-0.7, 0, 0.88)`
- Catcher twin: `3a789af8-2abb-4bd6-9d25-05f4bbe60653` (`akshays-workspace/sauvc-ball-catcher-5-finger`), attached to AUV `base_link` at `(0, 0, -0.16)`
- Blue 30-point drum twin: `52aba3e4-31fc-4741-a413-20c12993903d` at `(-1.0, 1.25, 0.0)`
- Cameras: `usb_cam1_forward` (nose, +X), `usb_cam2_down` (down), `usb_cam3_chase` (third-person outside AUV), `overview_cam` (static third-person on blue drum twin)
- Workflow: `SAUVC Partial Simulation Workflow` (`55512f98-f73b-4142-90e1-5b75ba5407f0`), execution target Simulation, active
- API key comes from `CYBERWAVE_API_KEY`; never commit it.

## Scripts

| Script | What it does |
|---|---|
| `inspect_twin.py` | print twin/asset/joint/sensor info (free) |
| `record_sim.py` | start bounded cloud sim, record `usb_cam2_down` + `usb_cam1_forward` side-by-side to MP4 |
| `third_person.py` | adds/uses `usb_cam3_chase`, records catcher rod+finger actuation with down-cam inset |
| `record_workflow.py` | starts sim, triggers the VLM workflow, records the chase camera until the run completes |
| `sauvc_demo.py` | early in-sim verification (camera frames, detectors, joint command round-trip) |
| `sauvc_mission.py` | scripted AUV flight via Drone Controller policy (`free_body_velocity` + `fixed_base=False`), descending/closing/flying to blue drum; **cloud ball grip is not reliable** |

All simulation scripts print a dry-run option that starts nothing; billable cloud
simulation is ~0.6 credits/hour. Scripts stop the simulation at the end unless
`--keep-sim` is passed.

## Workflow (`SAUVC Partial Simulation Workflow`)

```
manual trigger
  -> data_source: snapshot usb_cam3_chase (default sensor)
  -> call_model: Gemini 3.8 Flash — "white golf ball AND blue drum visible? yes/no"
  -> conditional: result contains "yes"
       -> send_joint_commands: catcher close (finger_1..5 -0.05, rods +0.9)
       -> timer 4 s
       -> send_joint_commands: catcher open/rest (finger_1..5 0.70, rods 0.0)
       -> send_alert: "SAUVC partial run: ball + blue drum detected, catcher actuated"
  -> send_alert: "SAUVC detection result (VLM)" (always logs the VLM answer)
```

Verified run (`demo_run/cw_workflow_run_summary.json`): status `success`, VLM `"yes"`,
`condition_met: true`, close/open joint commands `sent: true`, two alerts created.

Note: `data_source` `twin_image` reads the twin's default (first) camera sensor, so
the AUV twin sensor order is `[usb_cam3_chase, usb_cam2_down, usb_cam1_forward]`.
Node input values must be present in both `parameters` and
`metadata.input_mappings`; use `sensor_uuid` for the data-source twin reference.

## Scripted flight in the cloud sim

`Drone Controller` policy (`31528ee5-99a8-4315-b255-35647ed73306`) has MuJoCo adapter
`free_body_velocity`. Assigning it to the AUV and setting `fixed_base=False` enables:
`arm` + `takeoff` (hover ~1.19 m), `move_forward`/`move_backward`,
`strafe_left`/`strafe_right`, `ascend`/`descend`, `stop`, with live pose via
`twin.pose`. Horizontal moves drop out of hover, no attitude hold, coarse vertical
steps; `sauvc_mission.py` compensates with hops and attitude-compensated targets.

**Ball grip is not reliable in the cloud sim** — closing the fingers either misses or
flings the 20 g ball; see `CYBERWAVE_ACTUATOR_LIMITS.md` for exact schema tests and
Cyberwave's reply. The verified ball-in-drum pick-and-place clip in `demo.mp4` comes
from a separate local MuJoCo setup, not included in this public repo.
