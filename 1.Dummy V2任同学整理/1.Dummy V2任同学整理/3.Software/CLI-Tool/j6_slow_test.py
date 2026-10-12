#!/usr/bin/env python3
"""Safely apply a low J6 motor speed and run a one-degree test move."""

import argparse
import os
import statistics
import sys
import time


SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, SCRIPT_DIR)

from fibre import Event, Logger  # noqa: E402
import ref_tool  # noqa: E402


SERIAL_NUMBER = "315934803433"
# The firmware currently flashed on this controller reports J6 at 1:1.  The
# checked-in reference source still says 50:1, but that does not match the
# device's measured response with the gearbox removed.
J6_CONFIGURED_REDUCTION = 1.0
MOTOR_SPEED_DEG_S = 5.0
MOTOR_ACCEL_DEG_S2 = 10.0


def parse_args():
    parser = argparse.ArgumentParser(description="Run a guarded low-speed J6 test move.")
    parser.add_argument(
        "--delta-deg",
        type=float,
        default=1.0,
        help="Relative J6 motor-shaft movement in degrees; negative reverses direction (default: 1).",
    )
    args = parser.parse_args()
    if args.delta_deg == 0 or abs(args.delta_deg) > 5.0:
        parser.error("--delta-deg must be non-zero and within -5 to +5 degrees")
    return args


def read_motor_angle_deg(joint):
    """Convert the controller's virtual joint angle back to motor-shaft degrees."""
    return -float(joint.angle) * J6_CONFIGURED_REDUCTION


def sample_angles(joint, seconds=2.0, interval=0.05):
    samples = []
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        samples.append(read_motor_angle_deg(joint))
        time.sleep(interval)
    return samples


def describe(label, samples):
    if not samples:
        print(f"{label}: no samples")
        return
    span = max(samples) - min(samples)
    sigma = statistics.pstdev(samples) if len(samples) > 1 else 0.0
    print(
        f"{label}: mean={statistics.fmean(samples):.4f} deg, "
        f"peak-to-peak={span:.4f} deg, sigma={sigma:.4f} deg"
    )


def main():
    args = parse_args()
    shutdown = Event()
    joint = None
    try:
        print(f"Connecting to Dummy-Robot {SERIAL_NUMBER} ...", flush=True)
        device = ref_tool.find_any(
            path="usb",
            serial_number=SERIAL_NUMBER,
            search_cancellation_token=shutdown,
            channel_termination_token=shutdown,
            logger=Logger(verbose=False),
        )
        joint = device.robot.joint_6
        print("Connected. Sampling the current J6 state for 2 seconds ...", flush=True)
        describe("Before", sample_angles(joint))

        print("Disabling J6 before changing its motion limits ...", flush=True)
        joint.set_enable(False)
        time.sleep(0.5)

        speed_rps = MOTOR_SPEED_DEG_S / 360.0
        accel_rps2 = MOTOR_ACCEL_DEG_S2 / 360.0
        print(
            f"Using move speed={speed_rps:.8f} r/s ({MOTOR_SPEED_DEG_S:.1f} deg/s), "
            f"acceleration={accel_rps2:.8f} r/s^2 ({MOTOR_ACCEL_DEG_S2:.1f} deg/s^2) ...",
            flush=True,
        )
        joint.set_acceleration(accel_rps2)
        time.sleep(0.5)

        # Enabling always requests velocity mode in the motor firmware. Queue a
        # position-hold command immediately after it, using the position sampled
        # while disabled, so the bare shaft spends minimal time in velocity mode.
        start_motor_deg = read_motor_angle_deg(joint)
        start_turns = start_motor_deg / 360.0
        joint.set_enable(True)
        joint.set_position(start_turns)
        time.sleep(0.8)

        hold_samples = sample_angles(joint, seconds=1.5)
        describe("Enabled hold", hold_samples)
        start_motor_deg = statistics.fmean(hold_samples[-10:])
        target_motor_deg = start_motor_deg + args.delta_deg
        target_turns = target_motor_deg / 360.0
        print(
            f"Moving J6 motor shaft by {args.delta_deg:+.1f} deg: "
            f"{start_motor_deg:.4f} -> {target_motor_deg:.4f} deg ...",
            flush=True,
        )
        # Despite the legacy API parameter name `time`, the second argument is
        # a velocity in motor revolutions per second and does not write EEPROM.
        joint.set_position_with_time(target_turns, speed_rps)

        move_samples = sample_angles(joint, seconds=2.5)
        describe("After move/hold", move_samples[-30:])
        final_motor_deg = read_motor_angle_deg(joint)
        print(
            f"Final motor angle={final_motor_deg:.4f} deg, "
            f"measured delta={final_motor_deg - start_motor_deg:+.4f} deg",
            flush=True,
        )
    finally:
        if joint is not None:
            try:
                joint.set_enable(False)
                print("J6 disabled at the end of the test.", flush=True)
            except Exception as exc:
                print(f"WARNING: failed to disable J6: {exc}", file=sys.stderr, flush=True)
        shutdown.set()
        time.sleep(0.3)


if __name__ == "__main__":
    main()
