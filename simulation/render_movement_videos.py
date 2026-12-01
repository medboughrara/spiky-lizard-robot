"""
Render multi-angle HD movement videos (MP4) and looping GIF previews for the
Cursorial Spiky Lizard Robot GitHub Repository.

Generates inside ../media/videos/ and ../media/gifs/:
  1. 01_running_trot_chase_view.{mp4,gif}     - 3/4 isometric chase view of running trot
  2. 02_slalom_steering_navigation.{mp4,gif}  - Autonomous S-curve slalom steering maneuver
  3. 03_side_profile_foot_clearance.{mp4,gif} - Low side-elevation showing 27mm clearance & swing lift
  4. 04_top_down_tail_and_gait_wave.{mp4,gif} - Overhead view showing diagonal trot & 4-segment tail wave
"""
import math
import os
import shutil
import sys
import numpy as np
from PIL import Image
import imageio
import pybullet as p
import pybullet_data

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(HERE)
V2_SRC = r"c:\Users\Lenovo\Solidworks-MCP\lizard_robot_v2"
sys.path.insert(0, HERE if os.path.exists(os.path.join(HERE, "gait_controller.py")) else V2_SRC)

from gait_controller import compute_running_trot_targets
from run_interactive_3d_simulation import setup_robot_physics, apply_pd_targets

VID_DIR = os.path.join(REPO_ROOT, "media", "videos")
GIF_DIR = os.path.join(REPO_ROOT, "media", "gifs")
os.makedirs(VID_DIR, exist_ok=True)
os.makedirs(GIF_DIR, exist_ok=True)

URDF_PATH = os.path.join(HERE, "final_spiky_lizard.urdf")
if not os.path.exists(URDF_PATH):
    URDF_PATH = os.path.join(V2_SRC, "final_spiky_lizard.urdf")


def render_cam(target, yaw_deg, pitch_deg, dist, width=960, height=540):
    view_mat = p.computeViewMatrixFromYawPitchRoll(
        cameraTargetPosition=target,
        distance=dist,
        yaw=yaw_deg,
        pitch=pitch_deg,
        roll=0.0,
        upAxisIndex=2,
    )
    proj_mat = p.computeProjectionMatrixFOV(
        fov=45.0, aspect=float(width) / float(height), nearVal=0.02, farVal=6.0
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
    return np.reshape(rgba, (height, width, 4)).astype(np.uint8)[:, :, :3]


def save_video_and_gif(frames, stem, fps=20, gif_width=600):
    mp4_path = os.path.join(VID_DIR, f"{stem}.mp4")
    gif_path = os.path.join(GIF_DIR, f"{stem}.gif")

    writer = imageio.get_writer(
        mp4_path, fps=fps, codec="libx264", quality=8, ffmpeg_params=["-pix_fmt", "yuv420p"]
    )
    for fr in frames:
        writer.append_data(fr)
    writer.close()

    h, w = frames[0].shape[:2]
    gif_h = int(round(gif_width * h / float(w)))
    # Subsample slightly if long to keep GitHub GIFs light & snappy (~1.5-3.0 MB)
    stride = 2 if len(frames) > 70 else 1
    gif_imgs = [
        Image.fromarray(fr).resize((gif_width, gif_h), Image.Resampling.LANCZOS)
        for fr in frames[::stride]
    ]
    dur_ms = int(round(1000.0 * stride / float(fps)))
    gif_imgs[0].save(
        gif_path,
        save_all=True,
        append_images=gif_imgs[1:],
        duration=dur_ms,
        loop=0,
        optimize=True,
    )
    print(
        f"  Saved {stem}: MP4={os.path.getsize(mp4_path)/1024:.0f} KB ({len(frames)}f @ {fps}fps), "
        f"GIF={os.path.getsize(gif_path)/1024:.0f} KB ({len(gif_imgs)}f)",
        flush=True,
    )


def init_sim():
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
    joint_map, _ = setup_robot_physics(robot_id)
    neutral = {jn: 0.0 for jn in joint_map}
    for _ in range(60):
        apply_pd_targets(robot_id, joint_map, neutral)
        p.stepSimulation()
    return robot_id, joint_map, dt


def render_side_and_top_videos():
    print("=== RENDERING SIDE-PROFILE & TOP-DOWN VIDEOS (3.5s Straight Trot) ===", flush=True)
    robot_id, joint_map, dt = init_sim()
    side_frames = []
    top_frames = []
    cam_pos = [0.0, 0.0, 0.022]

    # 3.5 s @ 240 Hz = 840 steps; capture every 12 steps -> 70 frames @ 20 fps
    for step in range(840):
        t = (step + 1) * dt
        ramp = min(1.0, t / 0.30)
        targets, _ = compute_running_trot_targets(
            t, cadence_hz=2.5, steer_deg=0.0, tail_amp_deg=16.0 * ramp, theta_max_deg=26.0 * ramp, beta=0.50
        )
        apply_pd_targets(robot_id, joint_map, targets)
        p.stepSimulation()

        if step % 12 == 0:
            pos, _ = p.getBasePositionAndOrientation(robot_id)
            cam_pos[0] = 0.85 * cam_pos[0] + 0.15 * pos[0]
            cam_pos[1] = 0.85 * cam_pos[1] + 0.15 * pos[1]
            side_frames.append(render_cam([cam_pos[0], cam_pos[1], 0.020], 0.0, -7.0, 0.27, 960, 540))
            top_frames.append(render_cam([cam_pos[0], cam_pos[1], 0.020], 0.0, -88.0, 0.35, 960, 540))

    end_pos, _ = p.getBasePositionAndOrientation(robot_id)
    p.disconnect()
    print(f"  Straight run final pos=({end_pos[0]:.3f}, {end_pos[1]:.3f}) m", flush=True)
    save_video_and_gif(side_frames, "03_side_profile_foot_clearance", fps=20)
    save_video_and_gif(top_frames, "04_top_down_tail_and_gait_wave", fps=20)


def render_slalom_video():
    print("=== RENDERING SLALOM STEERING NAVIGATION VIDEO (5.0s S-Curve) ===", flush=True)
    robot_id, joint_map, dt = init_sim()
    frames = []
    cam_pos = [0.0, 0.0, 0.025]

    # 5.0 s @ 240 Hz = 1200 steps; capture every 12 steps -> 100 frames @ 20 fps
    for step in range(1200):
        t = (step + 1) * dt
        ramp = min(1.0, t / 0.30)
        if t < 0.9:
            steer = 0.0
        elif t < 2.4:
            steer = -22.0
        elif t < 3.9:
            steer = +22.0
        else:
            steer = 0.0

        targets, _ = compute_running_trot_targets(
            t, cadence_hz=2.5, steer_deg=steer * ramp, tail_amp_deg=18.0 * ramp, theta_max_deg=26.0 * ramp, beta=0.50
        )
        apply_pd_targets(robot_id, joint_map, targets)
        p.stepSimulation()

        if step % 12 == 0:
            pos, quat = p.getBasePositionAndOrientation(robot_id)
            yaw_rad = p.getEulerFromQuaternion(quat)[2]
            cam_pos[0] = 0.88 * cam_pos[0] + 0.12 * pos[0]
            cam_pos[1] = 0.88 * cam_pos[1] + 0.12 * pos[1]
            cam_yaw = 45.0 + math.degrees(yaw_rad) * 0.45
            frames.append(render_cam([cam_pos[0], cam_pos[1], 0.025], cam_yaw, -32.0, 0.37, 960, 540))

    end_pos, end_q = p.getBasePositionAndOrientation(robot_id)
    p.disconnect()
    print(
        f"  Slalom run final pos=({end_pos[0]:.3f}, {end_pos[1]:.3f}) m, yaw={math.degrees(p.getEulerFromQuaternion(end_q)[2]):.1f} deg",
        flush=True,
    )
    save_video_and_gif(frames, "02_slalom_steering_navigation", fps=20)


def copy_chase_view_video():
    print("=== COPYING VERIFIED CHASE-VIEW HD VIDEO & GIF ===", flush=True)
    src_mp4 = r"F:\project raia\spiky_lizard_robot\01_lizard_in_action\lizard_running_in_action.mp4"
    src_gif = r"F:\project raia\spiky_lizard_robot\01_lizard_in_action\lizard_running_in_action.gif"
    dst_mp4 = os.path.join(VID_DIR, "01_running_trot_chase_view.mp4")
    dst_gif = os.path.join(GIF_DIR, "01_running_trot_chase_view.gif")
    if os.path.exists(src_mp4) and os.path.exists(src_gif):
        shutil.copy2(src_mp4, dst_mp4)
        shutil.copy2(src_gif, dst_gif)
        print(
            f"  Copied 01_running_trot_chase_view: MP4={os.path.getsize(dst_mp4)/1024:.0f} KB, "
            f"GIF={os.path.getsize(dst_gif)/1024:.0f} KB",
            flush=True,
        )
    else:
        raise FileNotFoundError(f"Expected chase view video at {src_mp4}")


if __name__ == "__main__":
    copy_chase_view_video()
    render_side_and_top_videos()
    render_slalom_video()
    print("\nALL 4 MOVEMENT VIDEOS & GIFS GENERATED SUCCESSFULLY!", flush=True)
