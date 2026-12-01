"""Shared 21-DOF Cursorial Running Diagonal-Trot Gait Controller for Final Spiky Lizard."""
import math

SIDES = ("fl", "fr", "rl", "rr")


def _diagonal_phase(u_norm: float, beta: float = 0.50):
    """Compute normalized forward stride [-1..+1] and vertical lift angle [rad] for phase u in [0, 1)."""
    u = u_norm % 1.0
    if u < beta:
        s = u / beta
        stride_fwd = math.cos(math.pi * s)        # +1 forward at touchdown -> -1 backward at toe-off
        lift_rad = -0.035 * math.sin(math.pi * s) # -2 deg stance preload onto ground
        in_stance = True
    else:
        w = (u - beta) / (1.0 - beta)
        stride_fwd = -math.cos(math.pi * w)       # -1 backward -> +1 forward recovery in air
        lift_rad = +0.24 * math.sin(math.pi * w)  # +13.8 deg peak swing lift (~+10-18 mm foot clearance)
        in_stance = False
    return stride_fwd, lift_rad, in_stance


def compute_running_trot_targets(
    t_sec: float,
    cadence_hz: float = 2.5,
    steer_deg: float = 0.0,
    tail_amp_deg: float = 16.0,
    theta_max_deg: float = 26.0,
    beta: float = 0.50,
):
    """Return dict of joint_name -> target angle (rad) for all 21 revolute joints."""
    cadence = max(0.25, float(cadence_hz))
    u = (t_sec * cadence) % 1.0

    # Diagonal Pair A = (FL, RR); Diagonal Pair B = (FR, RL) at 180 deg phase offset
    stride_a, lift_a, stance_a = _diagonal_phase(u, beta=beta)
    stride_b, lift_b, stance_b = _diagonal_phase(u + 0.5, beta=beta)

    theta_max = math.radians(theta_max_deg)
    steer_clamped = max(-25.0, min(25.0, float(steer_deg)))
    steer_norm = steer_clamped / 25.0
    amp_left = theta_max * (1.0 - 0.55 * steer_norm)
    amp_right = theta_max * (1.0 + 0.55 * steer_norm)

    # Verified right-hand rule joint signs (+X fwd, +Y left, +Z up):
    # - Left legs (+Y): -hip_yaw swings forward (+X); +hip_lift raises UP (+Z)
    # - Right legs (-Y): +hip_yaw swings forward (+X); -hip_lift raises UP (+Z)
    fl_hy = -amp_left * stride_a
    fl_hl = +lift_a
    rr_hy = +amp_right * stride_a
    rr_hl = -lift_a

    fr_hy = +amp_right * stride_b
    fr_hl = -lift_b
    rl_hy = -amp_left * stride_b
    rl_hl = +lift_b

    targets = {
        "fl_hip_yaw_joint": fl_hy,
        "fl_hip_lift_joint": fl_hl,
        "fl_ankle_yaw_joint": -fl_hy,
        "fl_ankle_roll_joint": -fl_hl,

        "fr_hip_yaw_joint": fr_hy,
        "fr_hip_lift_joint": fr_hl,
        "fr_ankle_yaw_joint": -fr_hy,
        "fr_ankle_roll_joint": -fr_hl,

        "rl_hip_yaw_joint": rl_hy,
        "rl_hip_lift_joint": rl_hl,
        "rl_ankle_yaw_joint": -rl_hy,
        "rl_ankle_roll_joint": -rl_hl,

        "rr_hip_yaw_joint": rr_hy,
        "rr_hip_lift_joint": rr_hl,
        "rr_ankle_yaw_joint": -rr_hy,
        "rr_ankle_roll_joint": -rr_hl,

        # Active head stabilization looking into turns + gentle scan
        "neck_joint": math.radians(steer_clamped * 0.6) + math.radians(5.0) * math.sin(2.0 * math.pi * u),
    }

    # Traveling reptilian S-wave across all 4 articulated spiky tail vertebrae
    tail_amp_rad = math.radians(tail_amp_deg)
    steer_tail = math.radians(steer_clamped * 0.35)
    for k in range(1, 5):
        targets[f"tail_joint_{k}"] = -tail_amp_rad * math.sin(2.0 * math.pi * u - 0.55 * (k - 1)) - steer_tail

    phase_name = "PAIR_A_STANCE" if stance_a and not stance_b else (
        "PAIR_B_STANCE" if stance_b and not stance_a else "DOUBLE_SUPPORT"
    )
    return targets, phase_name
