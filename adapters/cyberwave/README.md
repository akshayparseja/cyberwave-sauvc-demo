# Cyberwave cloud-sim assets and scripts (`adapters/cyberwave`)

Environment notes, scripts and evidence from using Cyberwave's cloud MuJoCo
simulation for the SAUVC AUV scenario (Cohort 3).

## Environment

- Environment UUID: `f7618036-cc87-452f-9ec4-26353d2afd85` (`sauvc proxy Environment`)
- AUV twin: `ca4e5e73-90f4-4d50-8815-55e689e48106` (`akshays-workspace/sauvc-proxy-4`), stored pose `(-0.7, 0, 0.88)`
- Catcher twin: `3a789af8-2abb-4bd6-9d25-05f4bbe60653` (`akshays-workspace/sauvc-ball-catcher-5-finger`), attached to AUV `base_link` at `(0, 0, -0.16)`
- Blue 30-point drum twin: `52aba3e4-31fc-4741-a413-20c12993903d` at `(-1.0, 1.25, 0.0)`
- Cameras: `usb_cam1_forward` (nose, +X), `usb_cam2_down` (down), `usb_cam3_chase` (third-person outside AUV), `overview_cam` (static third-person on blue drum twin)
- API key comes from `CYBERWAVE_API_KEY`; never commit it.

## Scripts

| Script | What it does |
|---|---|
| `inspect_twin.py` | print twin/asset/joint/sensor info (free) |
| `record_sim.py` | start bounded cloud sim, record `usb_cam2_down` + `usb_cam1_forward` side-by-side to MP4 |
| `third_person.py` | adds/uses `usb_cam3_chase`, records catcher rod+finger actuation with down-cam inset |
| `sauvc_demo.py` | in-sim verification (camera frames, detectors, joint command round-trip) |
| `sauvc_mission.py` | scripted AUV flight via Drone Controller policy (`free_body_velocity` + `fixed_base=False`): takeoff, descend, close catcher, lift, fly to blue drum, open fingers |

All simulation scripts print a dry-run option that starts nothing; billable cloud
simulation is ~0.6 credits/hour. Scripts stop the simulation at the end unless
`--keep-sim` is passed.
