"""
==================================================================================
INTERACTIVE 3D SIMULATION - CURSORIAL RUNNING SPIKY LIZARD ROBOT (21-DOF CAD ASSEMBLY)
==================================================================================
- Real-time 60 FPS Hardware-Accelerated 3D Simulation (240 Hz Physics Stepping)
- Authoritative SolidWorks-Verified Meshes (chassis, spiky cover, sculpted spiky head,
  MG90S servos, couplers, sprawling legs, ankle pins, 5-toed feet, 4-seg spiky tail)
- Genuine 2-DOF Hips + 2-DOF Counter-Leveling Ankles (active swing foot clearance!)
- Live Camera Controls:
    * Rotate: Left-Click + Drag
    * Pan:    Right-Click + Drag / Ctrl + Drag
    * Zoom:   Mouse Scroll Wheel
- Real-time GUI Sliders (Right Panel):
    * Cadence (Hz): 1.0 to 4.0 Hz
    * Steer Yaw (deg): -25 to +25 deg (differential steering + head look + tail turn)
    * Tail Amp (deg): 0 to 30 deg
    * Follow Cam (0=Off, 1=On)
==================================================================================
"""
import os
import sys
import time
import traceback
import pybullet as p
import pybullet_data

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from gait_controller import compute_running_trot_targets, SIDES

urdf_path = os.path.join(HERE, "final_spiky_lizard.urdf")


def setup_robot_physics(robot_id):
    """Apply clean self-collision filtering, realistic low air damping, and high foot traction."""
    p.changeDynamics(robot_id, -1, linearDamping=0.04, angularDamping=0.08, lateralFriction=0.8, restitution=0.0)
    num_joints = p.getNumJoints(robot_id)
    joint_map = {}
    link_map = {}
    for i in range(num_joints):
        info = p.getJointInfo(robot_id, i)
        jname = info[1].decode("ascii")
        lname = info[12].decode("ascii")
        joint_map[jname] = i
        link_map[lname] = i
        p.changeDynamics(robot_id, i, linearDamping=0.04, angularDamping=0.08, lateralFriction=0.8, restitution=0.0)
        p.setCollisionFilterPair(robot_id, robot_id, -1, i, enableCollision=0)
        for j in range(i):
            p.setCollisionFilterPair(robot_id, robot_id, i, j, enableCollision=0)

    for side in SIDES:
        fname = f"{side}_foot_link"
        if fname in link_map:
            p.changeDynamics(
                robot_id,
                link_map[fname],
                lateralFriction=1.8,
                spinningFriction=0.05,
                rollingFriction=0.01,
                restitution=0.0,
            )
    return joint_map, link_map


def apply_pd_targets(robot_id, joint_map, targets):
    """Send smooth PD motor commands to all 21 joints using PyBullet POSITION_CONTROL."""
    for jname, q_des in targets.items():
        if jname not in joint_map:
            continue
        jidx = joint_map[jname]
        if "hip_yaw" in jname:
            p.setJointMotorControl2(robot_id, jidx, p.POSITION_CONTROL, targetPosition=q_des, force=0.60, positionGain=0.18, velocityGain=1.0, maxVelocity=12.0)
        elif "hip_lift" in jname:
            p.setJointMotorControl2(robot_id, jidx, p.POSITION_CONTROL, targetPosition=q_des, force=0.80, positionGain=0.18, velocityGain=1.0, maxVelocity=12.0)
        elif "ankle" in jname:
            p.setJointMotorControl2(robot_id, jidx, p.POSITION_CONTROL, targetPosition=q_des, force=0.35, positionGain=0.18, velocityGain=1.0, maxVelocity=15.0)
        else:
            p.setJointMotorControl2(robot_id, jidx, p.POSITION_CONTROL, targetPosition=q_des, force=0.25, positionGain=0.15, velocityGain=1.0, maxVelocity=12.0)


def main():
    print("=== STARTING INTERACTIVE 3D SIMULATION GUI ===", flush=True)
    try:
        p.connect(p.GUI)
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.setGravity(0, 0, -9.81)

        dt = 1.0 / 240.0
        substeps_per_frame = 4  # 240 Hz physics -> 60 FPS display
        p.setTimeStep(dt)
        p.setRealTimeSimulation(0)

        # Keep clean side slider panel while showing large viewport with shadows
        p.configureDebugVisualizer(p.COV_ENABLE_GUI, 1)
        p.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 1)
        p.configureDebugVisualizer(p.COV_ENABLE_RGB_BUFFER_PREVIEW, 0)
        p.configureDebugVisualizer(p.COV_ENABLE_DEPTH_BUFFER_PREVIEW, 0)
        p.configureDebugVisualizer(p.COV_ENABLE_SEGMENTATION_MARK_PREVIEW, 0)

        p.resetDebugVisualizerCamera(
            cameraDistance=0.34,
            cameraYaw=40.0,
            cameraPitch=-25.0,
            cameraTargetPosition=[0.0, 0.0, 0.040],
        )

        plane_id = p.loadURDF("plane.urdf")
        p.changeDynamics(plane_id, -1, lateralFriction=1.6, restitution=0.0)

        robot_id = p.loadURDF(
            urdf_path,
            basePosition=[0.0, 0.0, 0.0385],
            baseOrientation=[0.0, 0.0, 0.0, 1.0],
            flags=p.URDF_USE_INERTIA_FROM_FILE,
        )
        joint_map, _ = setup_robot_physics(robot_id)

        # Hold true all-zero neutral pose briefly to settle cleanly on all 4 soles
        neutral_targets = {jn: 0.0 for jn in joint_map}
        for _ in range(100):
            apply_pd_targets(robot_id, joint_map, neutral_targets)
            p.stepSimulation()

        slider_cadence = p.addUserDebugParameter("Cadence (Hz)", 1.0, 4.0, 2.5)
        slider_steer = p.addUserDebugParameter("Steer Yaw (deg)", -25.0, 25.0, 0.0)
        slider_tail = p.addUserDebugParameter("Tail Amp (deg)", 0.0, 30.0, 16.0)
        slider_cam_follow = p.addUserDebugParameter("Follow Cam (0=Off, 1=On)", 0, 1, 1)

        sim_t = 0.0
        cam_target = [0.0, 0.0, 0.040]
        frame_dt = dt * substeps_per_frame
        last_wall = time.time()

        print("\n>>> 3D SIMULATION IS RUNNING ON YOUR DESKTOP! <<<", flush=True)
        print("  - Use mouse in 3D window: Left-click rotate, right-click pan, scroll zoom.", flush=True)
        print("  - Adjust sliders on the right panel to dynamically steer and change sprint speed.", flush=True)
        print("  - Close this terminal window manually when you are done.\n", flush=True)

        while p.isConnected():
            cadence = p.readUserDebugParameter(slider_cadence)
            steer_deg = p.readUserDebugParameter(slider_steer)
            tail_deg = p.readUserDebugParameter(slider_tail)
            follow_cam = p.readUserDebugParameter(slider_cam_follow)

            for _ in range(substeps_per_frame):
                sim_t += dt
                ramp = min(1.0, sim_t / 0.30)
                targets, _ = compute_running_trot_targets(
                    sim_t,
                    cadence_hz=cadence,
                    steer_deg=steer_deg * ramp,
                    tail_amp_deg=tail_deg * ramp,
                    theta_max_deg=26.0 * ramp,
                    beta=0.50,
                )
                apply_pd_targets(robot_id, joint_map, targets)
                p.stepSimulation()

            if follow_cam > 0.5:
                try:
                    pos, _ = p.getBasePositionAndOrientation(robot_id)
                    cam_target[0] = 0.90 * cam_target[0] + 0.10 * pos[0]
                    cam_target[1] = 0.90 * cam_target[1] + 0.10 * pos[1]
                    cam_target[2] = 0.040
                    cam_info = p.getDebugVisualizerCamera()
                    dist = cam_info[10] if (cam_info and len(cam_info) > 10) else 0.34
                    yaw = cam_info[8] if (cam_info and len(cam_info) > 10) else 40.0
                    pitch = cam_info[9] if (cam_info and len(cam_info) > 10) else -25.0
                    p.resetDebugVisualizerCamera(
                        cameraDistance=dist,
                        cameraYaw=yaw,
                        cameraPitch=pitch,
                        cameraTargetPosition=cam_target,
                    )
                except Exception:
                    pass

            elapsed = time.time() - last_wall
            if frame_dt > elapsed:
                time.sleep(frame_dt - elapsed)
            last_wall = time.time()

    except Exception as e:
        print(f"\n[ERROR in Simulation]: {e}", flush=True)
        traceback.print_exc()
        print("\nPress Enter to exit...", flush=True)
        input()
    finally:
        if p.isConnected():
            p.disconnect()
        print("Simulation session closed.", flush=True)


if __name__ == "__main__":
    main()
