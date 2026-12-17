"""Demonstrate delay compensation on one point-to-point move (offline).

For a complete known move, set delay_compensation=True and supply velocity and
acceleration limits. Running this example needs a valid Shaper license, like
every Shaper entry point; it connects to no robot.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

from reforge_core.control.shaper import JointTrajectoryLimits, ShaperInterface

THIS_DIR = Path(__file__).resolve().parent
MODEL_DIRECTORY = THIS_DIR / "designed_model"

SAMPLE_TIME_S = 0.004
NUM_JOINTS = 6
MOVE_DURATION_S = 1.0
GOAL_POSITION_RAD = np.array([0.35, -0.30, 0.25, -0.20, 0.15, -0.10])
VELOCITY_LIMITS_RAD_S = np.full(NUM_JOINTS, 2.0)
ACCELERATION_LIMITS_RAD_S2 = np.full(NUM_JOINTS, 10.0)
# Test tolerance of this example only.
LIMIT_SLACK = 1e-9
MOTION_THRESHOLD_RAD = 1e-10
GOAL_TOLERANCE_RAD = 1e-8


def make_minimum_jerk_move() -> np.ndarray:
    """Build the desired move: minimum-jerk from zero to the goal [rad].

    Returns:
        Positions `[samples, NUM_JOINTS]` [rad] at `SAMPLE_TIME_S`, one sample per
        controller period from time zero.
    """
    samples = int(round(MOVE_DURATION_S / SAMPLE_TIME_S)) + 1
    phase = np.arange(samples) / (samples - 1)
    blend = 10 * phase**3 - 15 * phase**4 + 6 * phase**5
    return blend[:, None] * GOAL_POSITION_RAD[None, :]


def main(model_directory: Path) -> int:
    """Shape the move and check it against the limits.

    Args:
        model_directory: Model folder.

    Returns:
        Process exit status: 0 when the shaped trajectory passes the checks.
    """
    desired_rad = make_minimum_jerk_move()
    shaper = ShaperInterface(
        sample_time=SAMPLE_TIME_S,
        model_directory=str(model_directory),
        urdf_filepath="",  # Not used by this model folder.
        delay_compensation=True,
    )
    shaped = shaper.process_trajectory(
        command=desired_rad,
        limits=JointTrajectoryLimits(
            velocity_rad_s=VELOCITY_LIMITS_RAD_S,
            acceleration_rad_s2=ACCELERATION_LIMITS_RAD_S2,
        ),
    )
    moved = np.flatnonzero(
        np.max(np.abs(np.diff(shaped.positions, axis=0)), axis=1) > MOTION_THRESHOLD_RAD
    )
    end_s = float((moved[-1] + 1) * SAMPLE_TIME_S)
    peak_velocity = np.max(np.abs(shaped.velocities), axis=0)
    peak_acceleration = np.max(np.abs(shaped.accelerations), axis=0)
    within_limits = bool(
        np.all(peak_velocity <= VELOCITY_LIMITS_RAD_S + LIMIT_SLACK)
        and np.all(peak_acceleration <= ACCELERATION_LIMITS_RAD_S2 + LIMIT_SLACK)
    )
    reaches_goal = bool(
        np.allclose(shaped.positions[-1], GOAL_POSITION_RAD, atol=GOAL_TOLERANCE_RAD)
    )
    print(f"desired move end: {MOVE_DURATION_S:.3f} s")
    print(
        f"shaped samples: {shaped.positions.shape[0]}, joints: {shaped.positions.shape[1]}"
    )
    print(f"shaped motion end: {end_s:.3f} s")
    print(f"peak velocity / limit: {np.max(peak_velocity / VELOCITY_LIMITS_RAD_S):.3f}")
    print(
        "peak acceleration / limit: "
        f"{np.max(peak_acceleration / ACCELERATION_LIMITS_RAD_S2):.3f}"
    )
    ok = within_limits and reaches_goal
    print(f"Validation: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--model-directory", type=Path, default=MODEL_DIRECTORY)
    raise SystemExit(main(parser.parse_args().model_directory))
