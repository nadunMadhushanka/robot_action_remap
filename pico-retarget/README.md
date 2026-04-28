# PICO Motion Tracker — BVH Retargeting

This folder is a **self-contained** version of the retargeting pipeline
for BVH files captured with the **PICO Motion Tracker** (PICO 4 / 4 Ultra).

Existing files in the parent folder are **untouched**.

---

## Hardware & Software Required

| Item | Notes |
|---|---|
| PICO 4 / 4 Ultra headset | Firmware up to date |
| PICO Motion Trackers | 2 ankle + 1 waist (minimum) |
| **R800ZZ Motion Capture** app | Install from PICO app store or sideload |
| Python 3.9+ | Windows / Linux / Mac |
| `numpy` | `pip install numpy` |

---

## Capture Workflow

```
1. Wear the PICO headset + Motion Trackers
2. Open the R800ZZ Motion Capture app
3. Calibrate in T-pose when prompted
4. Record your motion sequence
5. The BVH file is saved inside the headset at:
       /Android/data/com.r800zz.r800MotionCapture/files/
6. Connect headset to PC via USB (enable File Transfer / MTP mode)
7. Copy the .bvh file to this folder
```

---

## PICO Skeleton (24 Joints)

```
Pelvis (root)
├── LEFT_HIP  -> LEFT_KNEE  -> LEFT_ANKLE  -> LEFT_FOOT
├── RIGHT_HIP -> RIGHT_KNEE -> RIGHT_ANKLE -> RIGHT_FOOT
├── SPINE1 -> SPINE2 -> SPINE3
│             ├── LEFT_COLLAR  -> LEFT_SHOULDER  -> LEFT_ELBOW  -> LEFT_WRIST  -> LEFT_HAND
│             ├── RIGHT_COLLAR -> RIGHT_SHOULDER -> RIGHT_ELBOW -> RIGHT_WRIST -> RIGHT_HAND
│             └── NECK -> HEAD
```

> **No finger tracking** — PICO trackers do not track individual fingers.

---

## Running the Script

```bash
cd pico-retarget

python bvh_retarget.py \
  --bvh  your_recording.bvh \
  --config robot_config_pico.json \
  --output robot_output.csv
```

---

## Verifying Joint Names

Before running, open your BVH file in a text editor and check the
`HIERARCHY` section for exact joint names. If the R800ZZ app uses
different capitalisation (e.g. `Left_Hip` vs `LEFT_HIP`), update
`robot_config_pico.json` to match exactly.

---

## Config Fields

| Field | Description |
|---|---|
| `bvh_joint` | Joint name exactly as in BVH HIERARCHY |
| `bvh_axis` | `"X"`, `"Y"`, or `"Z"` rotation axis |
| `min_deg` / `max_deg` | Robot hardware joint limits |
| `multiplier` | `1.0` normal · `-1.0` inverted motor |
| `offset_deg` | Zero-pose alignment offset (degrees) |

---

## File Structure

```
robot-action-transformation/
│
├── output.bvh                  ← original Blender/Mixamo capture
├── bvh_retarget.py             ← original 78-joint retargeter
├── robot_config.json           ← original config (78-joint names)
├── robot_output.csv            ← original output
│
└── pico-retarget/              ← THIS FOLDER (PICO version)
    ├── bvh_retarget.py         ← PICO-adapted retargeter
    ├── robot_config_pico.json  ← PICO 24-joint motor config
    ├── README.md               ← this file
    └── robot_output.csv        ← generated after you run the script
```
