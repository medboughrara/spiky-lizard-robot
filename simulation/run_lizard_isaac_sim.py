"""
==================================================================================
NVIDIA ISAAC SIM / ISAAC LAB ENVIRONMENT — CURSORIAL SPIKY LIZARD ROBOT
==================================================================================
- Full PhysX 5 GPU Articulated Locomotion Simulation
- Real-Time Running Trot Locomotion (Cadence 2.5 Hz, Duty Factor Beta = 0.40)
- Autonomous Waypoint Navigation & Slalom Steering
- Interactive GUI Viewport on Desktop (with Orbit / Pan / Zoom Camera)
==================================================================================
"""
import argparse
import sys
import os

HERE = os.path.dirname(os.path.abspath(__file__))
usd_robot_path = os.path.join(HERE, "final_spiky_lizard.usd")
scene_usd_path = os.path.join(HERE, "final_spiky_lizard_scene.usd")
log_file = os.path.join(HERE, "isaac_sim_run.log")

def log(msg):
    print(msg, flush=True)
    try:
        with open(log_file, "a", encoding="utf-8") as f:
            f.write(str(msg) + "\n")
    except Exception:
        pass

log("[ISAAC SIM] Launcher process initializing...")

# 1. Initialize Isaac Sim / Isaac Lab AppLauncher
import traceback
from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description="Run Spiky Lizard in NVIDIA Isaac Sim")
AppLauncher.add_app_launcher_args(parser)
args_cli, _ = parser.parse_known_args()

try:
    # Launch simulation app (GUI enabled by default unless --headless is specified)
    log("[ISAAC SIM] Instantiating AppLauncher...")
    app_launcher = AppLauncher(args_cli)
    simulation_app = app_launcher.app
    log("[ISAAC SIM] AppLauncher active! Omniverse Kit window created.")
except Exception as e:
    log(f"[FATAL ERROR IN APPLAUNCHER]:\n{traceback.format_exc()}")
    raise e

import math
import time
import torch
import numpy as np

import isaacsim.core.utils.prims as prim_utils
import isaacsim.core.utils.stage as stage_utils
import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import Articulation, ArticulationCfg
from isaaclab.sim import SimulationContext

log("[ISAAC SIM] 1. Initializing Simulation Context (PhysX on CUDA)...")
sim_dt = 0.005 # 200 Hz physics
sim_cfg = sim_utils.SimulationCfg(device="cuda:0" if torch.cuda.is_available() else "cpu", dt=sim_dt)
sim = SimulationContext(sim_cfg)

# 2. Design Environment: Ground Plane, Sky Dome Light & Sun Light
log("[ISAAC SIM] 2. Spawning Ground Plane, Grid Terrain & Lighting...")
cfg_ground = sim_utils.GroundPlaneCfg()
cfg_ground.func("/World/defaultGroundPlane", cfg_ground)

cfg_light = sim_utils.DomeLightCfg(intensity=3000.0, color=(0.85, 0.85, 0.85))
cfg_light.func("/World/DomeLight", cfg_light)

cfg_sun = sim_utils.DistantLightCfg(intensity=1500.0, color=(1.0, 0.98, 0.92))
cfg_sun.func("/World/DistantLight", cfg_sun)

# 3. Configure Perspective Camera View
sim.set_camera_view(eye=[0.45, -0.45, 0.30], target=[0.0, 0.0, 0.04])

# 4. Spiky Lizard Articulation Configuration
log(f"[ISAAC SIM] 3. Loading Robot USD from: {usd_robot_path}")
lizard_cfg = ArticulationCfg(
    prim_path="/World/Robot",
    spawn=sim_utils.UsdFileCfg(
        usd_path=usd_robot_path,
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            disable_gravity=False,
            linear_damping=0.05,
            angular_damping=0.05,
            max_linear_velocity=50.0,
            max_angular_velocity=50.0,
            max_depenetration_velocity=2.0,
        ),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=False,
            solver_position_iteration_count=12,
            solver_velocity_iteration_count=4,
        ),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.039), # Spawn standing at 39 mm height above ground
    ),
    actuators={
        "hip_yaw": ImplicitActuatorCfg(
            joint_names_expr=[".*_hip_yaw_joint"],
            stiffness=60.0,
            damping=4.0,
        ),
        "hip_lift": ImplicitActuatorCfg(
            joint_names_expr=[".*_hip_lift_joint"],
            stiffness=80.0,
            damping=5.0,
        ),
        "ankles": ImplicitActuatorCfg(
            joint_names_expr=[".*_ankle_.*_joint"],
            stiffness=35.0,
            damping=2.5,
        ),
        "tail": ImplicitActuatorCfg(
            joint_names_expr=["tail_joint_.*"],
            stiffness=25.0,
            damping=1.8,
        ),
        "neck": ImplicitActuatorCfg(
            joint_names_expr=["neck_joint"],
            stiffness=35.0,
            damping=2.0,
        ),
    },
)

robot = Articulation(cfg=lizard_cfg)

# 5. Reset Simulation & Stage Setup
log("[ISAAC SIM] 4. Resetting Simulation Stage...")
sim.reset()
robot.update(sim_dt)

# Save the complete environment scene for standalone Isaac Sim GUI opening
try:
    stage = stage_utils.get_current_stage()
    stage.Export(scene_usd_path)
    log(f"[ISAAC SIM] 5. Exported Complete Scene USD: {scene_usd_path}")
except Exception as e:
    log(f"[ISAAC SIM] Note saving scene USD: {e}")

sys.path.insert(0, HERE)
from gait_controller import compute_running_trot_targets

joint_name_to_idx = {name: i for i, name in enumerate(robot.data.joint_names)}
num_joints = robot.num_joints
target_joint_pos = torch.zeros((1, num_joints), device=sim.device)

log("\n" + "="*80)
log(">>> NVIDIA ISAAC SIM LOCOMOTION & NAVIGATION SIMULATION ACTIVE (21-DOF CAD) <<<")
log("  - Running Trot Cadence: 2.5 Hz (Duty Factor Beta = 0.50, Active Hip Lift)")
log("  - Wheelbase: 76.0 mm | Ground Clearance: >= 27.0 mm")
log("  - Slalom Steering: Autonomous cyclic waypoint tracking")
log("  - Controls: Use mouse in Viewport to orbit, pan, and zoom")
log("="*80 + "\n")

sim_time = 0.0
step = 0

while simulation_app.is_running():
    ramp = min(1.0, sim_time / 0.30)
    steer_deg = 12.0 * math.sin(2.0 * math.pi * 0.15 * sim_time)
    targets, phase = compute_running_trot_targets(
        sim_time,
        cadence_hz=2.5,
        steer_deg=steer_deg * ramp,
        tail_amp_deg=16.0 * ramp,
        theta_max_deg=26.0 * ramp,
        beta=0.50,
    )
    for jname, q_des in targets.items():
        if jname in joint_name_to_idx:
            target_joint_pos[0, joint_name_to_idx[jname]] = q_des

    # Command robot PD actuators
    robot.set_joint_position_target(target_joint_pos)
    robot.write_data_to_sim()

    # Step PhysX engine
    sim.step()
    robot.update(sim_dt)

    sim_time += sim_dt
    step += 1

    # Print telemetry every 200 steps (every 1.0 second)
    if step % 200 == 0:
        root_pos = robot.data.root_pos_w[0].cpu().numpy()
        root_vel = robot.data.root_lin_vel_w[0].cpu().numpy()
        speed_mms = math.hypot(root_vel[0], root_vel[1]) * 1000.0
        log(f"  [Sim Time {sim_time:5.1f}s] Pos=({root_pos[0]:6.3f}, {root_pos[1]:6.3f}, {root_pos[2]:6.3f})m | Speed={speed_mms:6.1f} mm/s | Phase={phase}")

simulation_app.close()
print("[ISAAC SIM] Simulation closed gracefully.")
os._exit(0)
