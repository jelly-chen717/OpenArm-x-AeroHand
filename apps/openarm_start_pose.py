"""Both-arm zero/start-pose recipe for the local console.

Right-arm targets (left mirrors with J1/J2/J4/J6/J7 same sign and J3/J5
opposite; J3/J5 are zero here, so both arms use the same values):

1. zero pose: J1..J6 = 0, J7 = +15;
2. J1 +15 and J2 -45 together, 3 s;
3. J1 -30 (absolute), J2 stays -45, J4 +90, 3 s;
4. J1 stays -30, J2 back to 0, J4 +120, 3 s -- the start pose.

The quick buttons go directly to step 1 or step 4. ``return_zero_steps`` leaves
the piano instead: it lifts J7 clear of the key bed first, then returns to the
start pose and withdraws to 0位.
"""
from dataclasses import dataclass

ZERO_DEG = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 15.0)
START_DEG = (-30.0, 0.0, 0.0, 120.0, 0.0, 0.0, 15.0)

ZERO_SECONDS = 3.0
J1_J2_SECONDS = 3.0
J1_J4_SECONDS = 3.0
START_SECONDS = 3.0
WRIST_SECONDS = 2.0
WITHDRAW_SECONDS = 3.0


@dataclass(frozen=True)
class PoseStep:
    name: str
    right_deg: tuple
    left_deg: tuple
    duration_s: float


def return_start_steps():
    """The installation-constrained order from free state to the start pose."""
    return (
        PoseStep("0位（J1～J6 为 0°，J7 +15°）", ZERO_DEG, ZERO_DEG, ZERO_SECONDS),
        PoseStep("J1 +15° / J2 −45°", (15., -45., 0., 0., 0., 0., 15.),
                 (15., -45., 0., 0., 0., 0., 15.), J1_J2_SECONDS),
        PoseStep("J1 −30° / J4 +90°", (-30., -45., 0., 90., 0., 0., 15.),
                 (-30., -45., 0., 90., 0., 0., 15.), J1_J4_SECONDS),
        PoseStep("起始位（J1 −30° / J2 0° / J4 +120° / J7 +15°）",
                 START_DEG, START_DEG, START_SECONDS),
    )


def return_zero_steps():
    """Exit the piano: lift J7 first, return to the start pose, then withdraw to 0位.

    The wrist lift happens before any other joint moves, so the fingers clear the
    key bed before the arm swings back. Every waypoint below is an absolute pose
    for the left arm; the right arm mirrors it with J3/J5 negated and the rest
    unchanged:

    1. current pose with J7 driven to +45 (every other joint holds where it is);
    2. start pose: J1 -30 / J2 0 / J4 +120 / J7 +15;
    3. withdrawal pose: J1 +12 / J2 -45 / J3 -20 / J4 +20 / J5 +20 / J6 0 / J7 +15;
    4. 0位: J1..J6 = 0, J7 = +15.

    The console holds the last target enabled, so the arms stop at 0位 live.
    """
    return (
        PoseStep("J7 +45°（先抬腕避让，其余轴保持当前位置）",
                 (None, None, None, None, None, None, 45.),
                 (None, None, None, None, None, None, 45.), WRIST_SECONDS),
        PoseStep("起始位（J1 −30° / J2 0° / J4 +120° / J7 +15°）",
                 START_DEG, START_DEG, START_SECONDS),
        PoseStep("退出位（J1 +12° / J2 −45° / J3 −20° / J4 +20° / J5 +20° / J6 0° / J7 +15°）",
                 (12., -45., 20., 20., -20., 0., 15.),
                 (12., -45., -20., 20., 20., 0., 15.), WITHDRAW_SECONDS),
        PoseStep("0位（J1～J6 为 0°，J7 +15°）", ZERO_DEG, ZERO_DEG, ZERO_SECONDS),
    )


def start_pose_step():
    """Shortcut: go straight to the calibrated start pose in both arms."""
    return PoseStep("起始位（J1 −30° / J2 0° / J4 +120° / J7 +15°）",
                    START_DEG, START_DEG, START_SECONDS)


def zero_step():
    """Shortcut: both arms straight to the revised mechanical zero."""
    return PoseStep("0位（J1～J6 为 0°，J7 +15°）", ZERO_DEG, ZERO_DEG, ZERO_SECONDS)
