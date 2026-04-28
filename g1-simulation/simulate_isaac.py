"""
NVIDIA Isaac Sim / Isaac Lab Standalone Trajectory Playback
Converts retargeted skeletal motion outputs into simulated hardware actuator overrides.
"""

import os
import sys
import pandas as pd
import numpy as np

# 1. Initialize the Omniverse Simulation Application first
from omni.isaac.kit import SimulationApp
CONFIG = {
    "width": 1280,
    "height": 720,
    "window_width": 1440,
    "window_height": 900,
    "headless": False,
    "renderer": "RayTracedLighting",
    "display_options": 3286,  # Standard options
}
simulation_app = SimulationApp(CONFIG)

# 2. Import core Isaac utility bindings AFTER app instantiation
import omni
from omni.isaac.core import World
from omni.isaac.core.robots import Robot
from omni.isaac.core.utils.types import ArticulationAction

# ------------------------------------------------------------------
# CONFIGURATION PATHS
# ------------------------------------------------------------------
CSV_PATH = "../g1_output.csv"
# Typically, Isaac Sim reads .usd (Universal Scene Description) assets. 
# You can import the URDF using Isaac's URDF importer extension.
ROBOT_USD_PATH = "./assets/g1.usd" 

def run_isaac_simulation():
    print("[INFO] Initializing Omniverse physics workspace...")
    world = World(stage_units_in_meters=1.0)
    
    # Create ground plane
    world.scene.add_default_ground_plane()

    if not os.path.exists(CSV_PATH):
        print(f"[ERROR] Retargeted trajectory CSV not found: {CSV_PATH}")
        simulation_app.close()
        return

    df = pd.read_csv(CSV_PATH)

    print(f"[INFO] Adding Unitree G1 reference prim to stage...")
    # Add articulated skeleton instance
    try:
        omni.usd.get_context().open_stage(ROBOT_USD_PATH)
        g1_robot = Robot(prim_path="/World/G1", name="g1_humanoid")
        world.scene.add(g1_robot)
    except Exception as e:
        print(f"[WARNING] Default G1 USD setup failed ({e}). Attempting base bindings...")
        g1_robot = Robot(prim_path="/World/Robot", name="g1_humanoid")

    # Initialize core controllers
    world.reset()
    
    # Query internal joint configuration mappings
    dof_names = g1_robot.dof_names
    print(f"\n--- Isaac Sim Articulation DOFs ({len(dof_names)}) ---")
    for i, name in enumerate(dof_names):
        print(f"DOF ID {i}: {name}")
    print("----------------------------------------------------\n")

    print("[INFO] Playing back data frames. Close GUI window to stop.")

    while simulation_app.is_running():
        for index, row in df.iterrows():
            if not simulation_app.is_running():
                break
            
            # Prepare target physical array states
            target_positions = np.zeros(g1_robot.num_dof)
            
            # Map column attributes dynamically
            for col in df.columns:
                if col in ['pos_x', 'pos_y', 'pos_z', 'quat_x', 'quat_y', 'quat_z', 'quat_w']:
                    continue
                    
                # Match CSV naming conventions
                candidates = [
                    col, 
                    col.replace('_skel', '_joint'), 
                    col.replace('_skel', ''),
                    col.replace('_joint', '')
                ]
                
                matched_dof_idx = -1
                for candidate in candidates:
                    if candidate in dof_names:
                        matched_dof_idx = dof_names.index(candidate)
                        break
                        
                if matched_dof_idx != -1:
                    deg_val = row[col]
                    # Isaac uses standard radian units for positional actions
                    rad_val = np.radians(deg_val)
                    target_positions[matched_dof_idx] = rad_val

            # Apply direct kinematic articulation commands
            g1_robot.apply_action(ArticulationAction(joint_positions=target_positions))
            
            # Advance graphics viewport clocks
            world.step(render=True)
            
        print("[INFO] Data sequence execution finished safely.")
        break

    simulation_app.close()

if __name__ == "__main__":
    run_isaac_simulation()
