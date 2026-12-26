# Ball catcher — hinged vertical zig-zag arm + 5 metal fingers

Replaces the 2-jaw handler in `sauvc proxy Environment`
(twin `3a789af8-2abb-4bd6-9d25-05f4bbe60653`, asset
`akshays-workspace/sauvc-ball-catcher-5-finger`).

| | |
|---|---|
| `make_catcher.py` | generator (primitives only) |
| `urdf/ball_catcher.urdf` | 13 links, 12 joints (11 revolute + 1 fixed) |
| `ball_catcher.zip` | upload package (`urdf/ball_catcher.urdf`) |
| `preview.png` | MuJoCo render (no ball — the ball is not part of the asset) |

## Frame and mounting

Asset frame = the AUV's `base_link` frame (X forward, Y left, Z up). The arm
hangs **down (−Z)** from the mount, so it attaches under the belly with zero
rotation:

```
attach_to_twin_uuid  AUV (ca4e5e73-…)
attach_to_link       base_link
attach_offset        (0, 0, -0.16)   # the usb_cam2_down position
rotation             0 0 0 1
```

## Geometry

- **Mount** `base_link` — 45 × 50 × 20 mm plate, collision included.
- **Hinged zig-zag** `rod_1 … rod_6` — 55 mm rods in the X–Z (vertical) plane,
  alternating ±0.55 rad from vertical, so the chain zig-zags straight down.
  Each rod has a **revolute joint about Y** (`rod_k_joint`, ±1.30 rad), a
  steel hinge pin (visual + collision), and collision on the rod itself.
- **Palm** `palm_link` — 68 mm steel disc + hub, held vertical, collisions.
- **Fingers** `finger_1 … 5` — 5 steel-grey fingers (0.62 0.64 0.67), 72°
  apart on a 30 mm radius, 45 mm proximal + 24 mm tip bent inward by 0.30 rad,
  dark grip pad; revolute joints about local X (`finger_k_joint`,
  −0.05…+0.70 rad). Collisions on proximal, tip and pad.
- **Ball fit (MuJoCo contact check, ball r 0.0213 m centred under the palm):**
  open +0.70 → 0 contacts (tips swing to >60 mm radial clearance);
  half-open +0.30 → 0 contacts; neutral 0.00 → light contact on all 5 fingers
  (grip); closed −0.05 → contact. So the ball fits when open and is held at
  neutral.
- Uploaded as `ball_catcher_v3.urdf` (fresh URL to defeat the Studio cache).

## Honest limits of the mechanism

- **URDF is a tree**, so this is a **serial hinged zig-zag** (like a folding
  tripod leg), not a closed-loop crossed-pair scissor. True crossing bars need
  loop constraints, which do not survive a URDF → MJCF export. Driving the rod
  hinges alternately folds/extend it.
- Dimensions are sketch values from the toy reference, not a mechanism
  analysis.
- No actuator stiffness/controller tuning — joints get motors in the export
  and the `Python SDK` teleop policy is attached.

## Down camera (`usb_cam2_down`) — fixed 2026-12-18

Declared sensor on the AUV twin: `parent_link = base_link`, position
`(0.10, 0, -0.46)` (below the frame cage, forward of the catcher), orientation
`w 0.7071, z -0.7071` → looks straight down, image-up = bow.

Why not `camera_down_link`/`(0,0,-0.16)`: the sensor used identity orientation
inside a link rotated +90° about Y, so a MuJoCo camera (looks along −Z) ended
up looking backward across the hull; and (0,0,−0.16) is the catcher mount.
Verified by loading the env export in MuJoCo: default = clean floor; AUV over
the ball = ball centred; AUV over the blue drum = blue octagon; catcher and
frame never in frame.

Note: `usb_cam1_forward` still has the same orientation problem (unchanged —
out of scope for this fix).

## Live state (verified 2026-12-18 via fresh environment export)

- Twin class `JointTwin`, 11 joints: `rod_1_joint…rod_6_joint`,
  `finger_1_joint…finger_5_joint`
- 16 motors in the exported scene (5 AUV thrusters + 11 catcher joints)
- Nested under AUV `base_link` at (0, 0, −0.16), identity rotation
- `visual_asset_status: renderable`; `controller_policy_uuid = 38ee81e3-…`
  (Python SDK teleop)

## Driving it via SDK

```python
t = cw.twin("akshays-workspace/sauvc-ball-catcher-5-finger", environment_id=ENV)
t.joints.set("rod_1_joint", 0.3, degrees=False)      # fold/unfold a rod hinge
t.joints.set("finger_1_joint", -0.5, degrees=False)  # close a finger
```
