"""Automated Physics, Foot Clearance & Multi-View Visual Verification in PyBullet DIRECT mode."""
import os
import sys
import math
import shutil
import numpy as np
from PIL import Image
import pybullet as p
import pybullet_data

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from gait_controller import compute_running_trot_targets, SIDES
from run_interactive_3d_simulation import setup_robot_physics, apply_pd_targets

ARTIFACT_DIRS = [
    r"C:\Users\Lenovo\.gemini\antigravity\brain\b723c475-d2cf-4fcf-9c08-5e02460ea9dd",
    r"C:\Users\Lenovo\.gemini\antigravity-ide\brain\b723c475-d2cf-4fcf-9c08-5e02460ea9dd",
]
URDF_PATH = os.path.join(HERE, "final_spiky_lizard.urdf")


def render_camera(target, yaw_deg, pitch_deg, dist, width=1280, height=720):
    view_mat = p.computeViewMatrixFromYawPitchRoll(
        cameraTargetPosition=target,
        distance=dist,
        yaw=yaw_deg,
        pitch=pitch_deg,
        roll=0.0,
        upAxisIndex=2,
    )
    proj_mat = p.computeProjectionMatrixFOV(
        fov=45.0, aspect=float(width) / float(height), nearVal=0.02, farVal=5.0
    )
    _, _, rgba, _, _ = p.getCameraImage(
        width=width,
        height=height,
        viewMatrix=view_mat,
        projectionMatrix=proj_mat,
        lightDirection=[0.6, -0.5, 1.2],
        lightColor=[1.0, 0.98, 0.94],
        lightAmbientCoeff=0.45,
        lightDiffuseCoeff=0.75,
        lightSpecularCoeff=0.30,
        shadow=1,
        renderer=p.ER_TINY_RENDERER,
    )
    arr = np.reshape(rgba, (height, width, 4)).astype(np.uint8)
    return Image.fromarray(arr[:, :, :3], mode="RGB")


def save_shot(img, name):
    out = os.path.join(HERE, name)
    img.save(out)
    print(f"  Saved verification render: {out}", flush=True)
    for ad in ARTIFACT_DIRS:
        if os.path.exists(ad):
            shutil.copy2(out, os.path.join(ad, name))


def main():
    p.connect(p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)
    dt = 1.0 / 240.0
    p.setTimeStep(dt)

    plane_id = p.loadURDF("plane.urdf")
    p.changeDynamics(plane_id, -1, lateralFriction=1.6, restitution=0.0)

    robot_id = p.loadURDF(
        URDF_PATH,
        basePosition=[0.0, 0.0, 0.0385],
        baseOrientation=[0.0, 0.0, 0.0, 1.0],
        flags=p.URDF_USE_INERTIA_FROM_FILE,
    )
    joint_map, link_map = setup_robot_physics(robot_id)
    print(f"Loaded URDF with {p.getNumJoints(robot_id)} joints.", flush=True)

    # 1. Neutral Settling Verification (0.5 s)
    print("\n=== 1. NEUTRAL SETTLING CHECK (0.5 s) ===", flush=True)
    neutral_targets = {jn: 0.0 for jn in joint_map}
    for _ in range(120):
        apply_pd_targets(robot_id, joint_map, neutral_targets)
        p.stepSimulation()

    pos0, quat0 = p.getBasePositionAndOrientation(robot_id)
    eul0 = p.getEulerFromQuaternion(quat0)
    roll0, pitch0, yaw0 = [math.degrees(v) for v in eul0]
    contacts0 = p.getContactPoints(robot_id, plane_id)
    foot_forces = {}
    for s in SIDES:
        idx = link_map[f"{s}_foot_link"]
        fn = sum(c[9] for c in contacts0 if c[3] == idx)
        foot_forces[s] = round(fn, 3)

    print(f"  Settled Base Pos: ({pos0[0]:+.4f}, {pos0[1]:+.4f}, {pos0[2]:+.4f}) m | Roll={roll0:+.2f} deg, Pitch={pitch0:+.2f} deg", flush=True)
    print(f"  Foot Ground Forces [N]: {foot_forces}", flush=True)

    assert 0.035 <= pos0[2] <= 0.042, f"Unexpected neutral Z: {pos0[2]}"
    assert abs(roll0) < 3.0 and abs(pitch0) < 3.0, f"Unexpected neutral tilt: r={roll0}, p={pitch0}"
    for s in SIDES:
        assert foot_forces[s] > 0.05, f"Foot {s} not contacting ground in neutral stance! forces={foot_forces}"

    # Render neutral iso, side, top views
    save_shot(render_camera([pos0[0], pos0[1], 0.02], 42.0, -24.0, 0.30), "verify_sim_iso.png")
    save_shot(render_camera([pos0[0], pos0[1], 0.01], 0.0, -8.0, 0.28), "verify_sim_side.png")
    save_shot(render_camera([pos0[0], pos0[1], 0.01], 0.0, -88.0, 0.34), "verify_sim_top.png")

    # 2. 4.0 Second Forward Cursorial Running Trot Verification
    print("\n=== 2. 4.0s CONTINUOUS RUNNING TROT VERIFICATION (2.5 Hz) ===", flush=True)
    total_steps = int(4.0 / dt)
    min_z, max_z = 999.0, -999.0
    max_roll, max_pitch = 0.0, 0.0
    foot_min_z = {s: 999.0 for s in SIDES}
    foot_max_z = {s: -999.0 for s in SIDES}
    captured_midstride = False

    for step in range(total_steps):
        t = (step + 1) * dt
        ramp = min(1.0, t / 0.30)
        targets, _ = compute_running_trot_targets(
            t, cadence_hz=2.5, steer_deg=0.0, tail_amp_deg=16.0 * ramp, theta_max_deg=26.0 * ramp, beta=0.50
        )
        apply_pd_targets(robot_id, joint_map, targets)
        p.stepSimulation()

        pos, quat = p.getBasePositionAndOrientation(robot_id)
        eul = p.getEulerFromQuaternion(quat)
        r_deg, p_deg, y_deg = [math.degrees(v) for v in eul]
        min_z = min(min_z, pos[2])
        max_z = max(max_z, pos[2])
        max_roll = max(max_roll, abs(r_deg))
        max_pitch = max(max_pitch, abs(p_deg))

        for s in SIDES:
            f_idx = link_map[f"{s}_foot_link"]
            ls = p.getLinkState(robot_id, f_idx)
            # Compute sole bottom Z directly from world position and local sole offset -0.01275m
            f_pos, f_quat = ls[4], ls[5]
            rot_m = np.array(p.getMatrixFromQuaternion(f_quat)).reshape(3, 3)
            sole_w = np.array(f_pos) + rot_m @ np.array([0.007, 0.0, -0.01275])
            foot_min_z[s] = min(foot_min_z[s], float(sole_w[2]))
            foot_max_z[s] = max(foot_max_z[s], float(sole_w[2]))

        # Capture mid-stride shot at peak swing (t ≈ 1.88 s -> u = 0.70, Pair B stance, Pair A peak swing)
        if not captured_midstride and t >= 1.88:
            captured_midstride = True
            save_shot(render_camera([pos[0], pos[1], 0.02], 52.0, -20.0, 0.30), "verify_sim_midstride.png")

    pos_f, quat_f = p.getBasePositionAndOrientation(robot_id)
    eul_f = p.getEulerFromQuaternion(quat_f)
    delta_x = pos_f[0] - pos0[0]
    delta_y = pos_f[1] - pos0[1]
    yaw_f = math.degrees(eul_f[2])

    print(f"  Final Pos after 4.0s: ({pos_f[0]:+.4f}, {pos_f[1]:+.4f}, {pos_f[2]:+.4f}) m | Avg Speed={delta_x/4.0*1000:.1f} mm/s", flush=True)
    print(f"  Lateral Drift dY={delta_y:+.4f} m | Final Yaw={yaw_f:+.2f} deg", flush=True)
    print(f"  Base Z range: [{min_z:.4f}, {max_z:.4f}] m | Max |Roll|={max_roll:.2f} deg, Max |Pitch|={max_pitch:.2f} deg", flush=True)
    for s in SIDES:
        print(f"  Foot {s.upper()} Sole Z range: [{foot_min_z[s]*1000:+5.2f}, {foot_max_z[s]*1000:+5.2f}] mm", flush=True)

    assert delta_x > 0.45, f"Robot did not sprint forward along +X! delta_x={delta_x:.3f}m"
    assert abs(delta_y) < 0.25 and abs(yaw_f) < 25.0, f"Excessive drift/yaw: dY={delta_y:.3f}, yaw={yaw_f:.2f}"
    assert 0.028 <= min_z and max_z <= 0.065, f"Height unstable: [{min_z:.4f}, {max_z:.4f}]"
    assert max_roll < 12.0 and max_pitch < 12.0, f"Excessive body tilt: roll={max_roll:.2f}, pitch={max_pitch:.2f}"
    for s in SIDES:
        assert foot_min_z[s] < 0.002, f"Foot {s} never touched ground: min_z={foot_min_z[s]}"
        assert foot_max_z[s] > 0.005, f"Foot {s} never lifted during swing: max_z={foot_max_z[s]}"

    p.disconnect()
    print("\n=== ALL PYBULLET VERIFICATION ASSERTIONS PASSED! ===", flush=True)


if __name__ == "__main__":
    main()
