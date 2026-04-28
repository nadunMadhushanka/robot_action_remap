"""
pico-retarget / bvh_retarget.py
================================
Retargets PICO Motion Tracker BVH files to a Unitree-H1-style humanoid robot.

Output CSV columns
------------------
  pos_x  pos_y  pos_z                      ← root position (scaled to metres)
  quat_w  quat_x  quat_y  quat_z           ← root orientation as quaternion
  left/right_hip_pitch/roll/yaw_joint
  left/right_knee_joint
  left/right_ankle_pitch/roll_joint
  waist_yaw/roll/pitch_joint
  left/right_shoulder_pitch/roll/yaw_joint
  left/right_elbow_joint
  left/right_wrist_roll/pitch/yaw_joint

Config entry types (robot_config_pico.json)
-------------------------------------------
  "position"   → raw BVH position channel value × scale
  "quaternion" → ZYX Euler from root joint converted to [w, x, y, z]
                 (expands into 4 columns automatically)
  "rotation"   → single Euler angle with multiplier + offset + clamp

Usage
-----
  python bvh_retarget.py --bvh <file.bvh> --config robot_config_pico.json --output robot_output.csv

Dependencies: numpy  (pip install numpy)
"""

import argparse
import csv
import json
import re

import numpy as np


# ─────────────────────────────────────────────────────────────────────────────
# 1.  BVH PARSER
# ─────────────────────────────────────────────────────────────────────────────

def parse_bvh(filepath: str):
    """
    Returns
    -------
    joint_channels  : { joint_name -> [channel_label, ...] }
    joint_col_start : { joint_name -> first_absolute_column_index }
    frames          : np.ndarray  shape (F, N)
    frame_time      : float
    """
    joint_channels: dict[str, list[str]] = {}
    joint_order:    list[str]            = []

    with open(filepath, "r") as fh:
        lines = fh.readlines()

    motion_start = None
    for i, line in enumerate(lines):
        if line.strip().upper() == "MOTION":
            motion_start = i
            break
    if motion_start is None:
        raise ValueError("No MOTION section found in BVH file.")

    hierarchy_lines = lines[:motion_start]
    motion_lines    = lines[motion_start:]

    current_joint = None
    for line in hierarchy_lines:
        stripped = line.strip()
        m = re.match(r"^(ROOT|JOINT)\s+(\S+)", stripped, re.IGNORECASE)
        if m:
            current_joint = m.group(2)
            joint_order.append(current_joint)
            joint_channels[current_joint] = []
            continue
        m = re.match(r"^CHANNELS\s+(\d+)\s+(.+)", stripped, re.IGNORECASE)
        if m and current_joint:
            n_ch   = int(m.group(1))
            labels = m.group(2).split()[:n_ch]
            joint_channels[current_joint] = labels

    joint_col_start: dict[str, int] = {}
    col = 0
    for jname in joint_order:
        joint_col_start[jname] = col
        col += len(joint_channels[jname])

    frame_time       = 0.0
    frame_data_lines: list[str] = []

    for line in motion_lines[1:]:
        stripped = line.strip()
        if stripped.upper().startswith("FRAME TIME:"):
            frame_time = float(stripped.split(":")[1].strip())
        elif stripped and not stripped.upper().startswith("FRAMES:"):
            frame_data_lines.append(stripped)

    frames = np.array(
        [[float(v) for v in ln.split()] for ln in frame_data_lines],
        dtype=np.float64,
    )
    return joint_channels, joint_col_start, frames, frame_time


# ─────────────────────────────────────────────────────────────────────────────
# 2.  COLUMN RESOLVERS
# ─────────────────────────────────────────────────────────────────────────────

def resolve_channel_col(
    joint_name:      str,
    channel_label:   str,          # exact label, e.g. "Xposition" or "Zrotation"
    joint_channels:  dict,
    joint_col_start: dict,
) -> int:
    if joint_name not in joint_channels:
        raise KeyError(
            f"Joint '{joint_name}' not found.\n"
            f"Available: {list(joint_channels.keys())}"
        )
    for local_idx, label in enumerate(joint_channels[joint_name]):
        if label.lower() == channel_label.lower():
            return joint_col_start[joint_name] + local_idx
    raise ValueError(
        f"Channel '{channel_label}' not found for joint '{joint_name}'. "
        f"Available: {joint_channels[joint_name]}"
    )


def resolve_rotation_col(
    joint_name:      str,
    axis:            str,          # "X", "Y", or "Z"
    joint_channels:  dict,
    joint_col_start: dict,
) -> int:
    return resolve_channel_col(
        joint_name, f"{axis}rotation", joint_channels, joint_col_start
    )


# ─────────────────────────────────────────────────────────────────────────────
# 3.  QUATERNION CONVERSION  (ZYX Euler → quaternion, numpy only)
# ─────────────────────────────────────────────────────────────────────────────

def euler_zyx_to_quat(z_deg: float, y_deg: float, x_deg: float):
    """
    Convert ZYX intrinsic Euler angles (degrees) to quaternion [w, x, y, z].
    BVH root channels are  Zrotation Yrotation Xrotation  → ZYX order.
    """
    z = np.radians(z_deg)
    y = np.radians(y_deg)
    x = np.radians(x_deg)

    cz, sz = np.cos(z / 2), np.sin(z / 2)
    cy, sy = np.cos(y / 2), np.sin(y / 2)
    cx, sx = np.cos(x / 2), np.sin(x / 2)

    qw = cz * cy * cx + sz * sy * sx
    qx = cz * cy * sx - sz * sy * cx
    qy = cz * sy * cx + sz * cy * sx
    qz = sz * cy * cx - cz * sy * sx

    return float(qw), float(qx), float(qy), float(qz)


# ─────────────────────────────────────────────────────────────────────────────
# 4.  TRANSFORM + CONSTRAINTS
# ─────────────────────────────────────────────────────────────────────────────

def transform_angle(raw_deg: float, multiplier: float = 1.0, offset_deg: float = 0.0) -> float:
    return raw_deg * multiplier + offset_deg

def apply_constraints(angle_deg: float, min_deg: float, max_deg: float) -> float:
    return float(np.clip(angle_deg, min_deg, max_deg))


# ─────────────────────────────────────────────────────────────────────────────
# 5.  CONFIG COMPILER  — resolves everything before processing frames
# ─────────────────────────────────────────────────────────────────────────────

def compile_config(config: dict, joint_channels: dict, joint_col_start: dict):
    """
    Walk the config 'columns' list and build a list of resolved descriptors.
    Each descriptor is a dict the frame-loop can act on directly.

    Types handled
    -------------
    "position"   → {"type":"position",   "col":int, "scale":float, "name":str}
    "quaternion" → {"type":"quaternion",  "cols":[z_col,y_col,x_col], "names":[w,x,y,z]}
    "rotation"   → {"type":"rotation",   "col":int, "name":str,
                     "multiplier":float, "offset_deg":float,
                     "min_deg":float,    "max_deg":float}
    """
    compiled = []

    for entry in config["columns"]:
        ctype = entry["type"]
        joint = entry["bvh_joint"]

        if ctype == "position":
            col = resolve_channel_col(joint, entry["bvh_channel"],
                                      joint_channels, joint_col_start)
            compiled.append({
                "type":  "position",
                "name":  entry["name"],
                "col":   col,
                "scale": float(entry.get("scale", 1.0)),
            })

        elif ctype == "quaternion":
            # expect the root joint to have Zrotation Yrotation Xrotation channels
            z_col = resolve_rotation_col(joint, "Z", joint_channels, joint_col_start)
            y_col = resolve_rotation_col(joint, "Y", joint_channels, joint_col_start)
            x_col = resolve_rotation_col(joint, "X", joint_channels, joint_col_start)
            prefix = entry.get("name", "quat")
            compiled.append({
                "type":   "quaternion",
                "names":  [f"{prefix}_x", f"{prefix}_y",
                           f"{prefix}_z", f"{prefix}_w"],
                "z_col":  z_col,
                "y_col":  y_col,
                "x_col":  x_col,
            })

        elif ctype == "rotation":
            col = resolve_rotation_col(joint, entry["bvh_axis"],
                                       joint_channels, joint_col_start)
            compiled.append({
                "type":        "rotation",
                "name":        entry["name"],
                "col":         col,
                "multiplier":  float(entry.get("multiplier", 1.0)),
                "offset_deg":  float(entry.get("offset_deg", 0.0)),
                "min_deg":     float(entry["min_deg"]),
                "max_deg":     float(entry["max_deg"]),
            })

        else:
            raise ValueError(f"Unknown column type: '{ctype}'")

    return compiled


def header_from_compiled(compiled: list) -> list[str]:
    headers = []
    for desc in compiled:
        if desc["type"] == "quaternion":
            headers.extend(desc["names"])
        else:
            headers.append(desc["name"])
    return headers


# ─────────────────────────────────────────────────────────────────────────────
# 6.  MAIN PIPELINE
# ─────────────────────────────────────────────────────────────────────────────

def retarget(bvh_path: str, config_path: str, output_path: str, write_header: bool = False) -> None:

    with open(config_path, "r") as fh:
        config = json.load(fh)

    joint_channels, joint_col_start, frames, frame_time = parse_bvh(bvh_path)
    total_frames, total_cols = frames.shape

    print(f"[INFO] BVH loaded   : {total_frames} frames, {total_cols} cols/frame")
    print(f"[INFO] Frame time   : {frame_time:.6f}s  ({1/frame_time:.1f} fps)")
    print(f"[INFO] Joints found : {len(joint_channels)}")

    compiled = compile_config(config, joint_channels, joint_col_start)
    headers  = header_from_compiled(compiled)

    print(f"[INFO] Output cols  : {len(headers)}  -> {headers}")

    with open(output_path, "w", newline="") as csv_fh:
        writer = csv.writer(csv_fh)
        if write_header:
            writer.writerow(headers)

        for frame_idx, row in enumerate(frames):
            values: list = []

            for desc in compiled:
                t = desc["type"]

                if t == "position":
                    val = row[desc["col"]] * desc["scale"]
                    values.append(round(val, 8))

                elif t == "quaternion":
                    z_deg = row[desc["z_col"]]
                    y_deg = row[desc["y_col"]]
                    x_deg = row[desc["x_col"]]
                    qw, qx, qy, qz = euler_zyx_to_quat(z_deg, y_deg, x_deg)
                    values.extend([
                        round(qx, 8), round(qy, 8),
                        round(qz, 8), round(qw, 8),
                    ])

                elif t == "rotation":
                    raw   = row[desc["col"]]
                    angle = transform_angle(raw, desc["multiplier"], desc["offset_deg"])
                    angle = apply_constraints(angle, desc["min_deg"], desc["max_deg"])
                    values.append(round(angle, 6))

            writer.writerow(values)

    print("[INFO] CSV written -> " + output_path + "  (" + str(total_frames) + " rows)")


# ─────────────────────────────────────────────────────────────────────────────
# 7.  CLI
# ─────────────────────────────────────────────────────────────────────────────

def main() -> None:
    parser = argparse.ArgumentParser(
        description="Retarget PICO Motion Tracker BVH to Unitree-H1-style robot CSV."
    )
    parser.add_argument("--bvh",    required=True, help="Path to PICO .bvh file")
    parser.add_argument("--config", required=True, help="Path to robot_config_pico.json")
    parser.add_argument("--output", required=True, help="Output .csv path")
    parser.add_argument("--header", action="store_true", help="Write column names as first row (default: off)")
    args = parser.parse_args()

    retarget(
        bvh_path=args.bvh,
        config_path=args.config,
        output_path=args.output,
        write_header=args.header,
    )


if __name__ == "__main__":
    main()
