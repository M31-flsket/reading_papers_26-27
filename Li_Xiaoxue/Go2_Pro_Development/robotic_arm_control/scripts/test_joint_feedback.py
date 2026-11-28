#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Real-time joint feedback test for myCobot 280.
Moves one joint by a small angle and monitors feedback.
Compatible with Python 3.6.
"""

import sys
import os
import time
import math

PROJECT_ROOT = os.path.dirname(
    os.path.dirname(os.path.abspath(__file__))
)
sys.path.insert(0, PROJECT_ROOT)

from robot.mycobot_driver import MyCobotDriver


JOINT_ID = 1
ANGLE_STEP = 2.0
SPEED = 10

POLL_INTERVAL = 0.5
TIMEOUT = 15.0
POSITION_TOLERANCE = 1.0
MOVEMENT_THRESHOLD = 0.2
STABLE_COUNT_REQUIRED = 3


def validate_angles(angles):
    """Validate six numeric joint angles."""
    if not isinstance(angles, (list, tuple)):
        return False

    if len(angles) != 6:
        return False

    for angle in angles:
        if not isinstance(angle, (int, float)):
            return False

        if not math.isfinite(float(angle)):
            return False

    return True


def main():
    robot = MyCobotDriver()

    motion_command_sent = False

    try:
        if not robot.connect():
            raise RuntimeError("Failed to connect to robot.")

        # Read initial state.
        state = robot.get_robot_state()

        if not state["connected"]:
            raise RuntimeError("Controller is disconnected.")

        if state["moving"] != 0:
            raise RuntimeError("Robot is moving. Test cancelled.")

        if state["power_on"] != 1:
            raise RuntimeError("Robot power is not confirmed ON.")

        angles = state["angles"]

        if not validate_angles(angles):
            raise RuntimeError("Invalid initial joint angle data.")

        current_angle = float(angles[JOINT_ID - 1])
        target_angle = current_angle + ANGLE_STEP

        robot.check_joint_limit(JOINT_ID, target_angle)

        print("\n========== Joint Feedback Test ==========")
        print("Joint ID: J{}".format(JOINT_ID))
        print("Initial angle: {:.2f} deg".format(current_angle))
        print("Target angle: {:.2f} deg".format(target_angle))
        print("Angle step: {:.2f} deg".format(ANGLE_STEP))
        print("Speed: {}".format(SPEED))
        print("Feedback interval: {} s".format(POLL_INTERVAL))
        print("=========================================")

        # Verify the initial position immediately before motion.
        angles = robot.get_angles()

        if not validate_angles(angles):
            raise RuntimeError("Invalid angle data before motion.")

        latest_angle = float(angles[JOINT_ID - 1])

        if abs(latest_angle - current_angle) > 1.0:
            raise RuntimeError(
                "Joint position changed before motion. Test cancelled."
            )

        if robot.is_moving() != 0:
            raise RuntimeError(
                "Robot is not confirmed stopped. Test cancelled."
            )

        print("\nStarting J{} motion...".format(JOINT_ID))

        robot.send_angle(JOINT_ID, target_angle, SPEED)
        motion_command_sent = True

        start_time = time.time()
        motion_started = False
        stable_count = 0
        final_angle = None

        print("\n========== Real-time Feedback ==========")

        while time.time() - start_time < TIMEOUT:
            time.sleep(POLL_INTERVAL)

            elapsed = time.time() - start_time

            # Read joint angles.
            angles = robot.get_angles()

            if not validate_angles(angles):
                raise RuntimeError("Invalid joint angle feedback.")

            current = float(angles[JOINT_ID - 1])

            # Read motion status.
            moving = robot.is_moving()

            if moving not in (0, 1):
                raise RuntimeError("Invalid motion status.")

            moving_text = "MOVING" if moving == 1 else "STOPPED"

            print(
                "Elapsed: {:5.1f}s | J{}: {:7.2f} deg | "
                "Moving: {}".format(
                    elapsed, JOINT_ID, current, moving_text
                )
            )

            # Detect actual joint movement.
            if not motion_started:
                if abs(current - current_angle) >= MOVEMENT_THRESHOLD:
                    motion_started = True
                    print(">>> Joint movement detected.")

            if motion_started:
                error = abs(target_angle - current)

                if error <= POSITION_TOLERANCE and moving == 0:
                    stable_count += 1
                else:
                    stable_count = 0

                if stable_count >= STABLE_COUNT_REQUIRED:
                    final_angle = current
                    print(">>> Target position stable.")
                    break

        print("========================================")

        if not motion_started:
            raise RuntimeError(
                "No joint movement detected within timeout."
            )

        if final_angle is None:
            raise RuntimeError(
                "Target was not confirmed stable within timeout."
            )

        print("\n========== Test Result ==========")
        print("Initial angle: {:.2f} deg".format(current_angle))
        print("Target angle: {:.2f} deg".format(target_angle))
        print("Final angle: {:.2f} deg".format(final_angle))
        print("Position error: {:.2f} deg".format(
            abs(target_angle - final_angle)
        ))
        print("Feedback test: PASSED")
        print("=================================")

    except KeyboardInterrupt:
        print("\nTest interrupted by user.")

        if motion_command_sent:
            try:
                robot.stop()
                print("Stop command sent.")
            except Exception as e:
                print("Stop command failed: {}".format(e))
                print("Use physical emergency stop or cut power if needed.")

    except Exception as e:
        print("\nTest failed: {}".format(e))

        if motion_command_sent:
            try:
                robot.stop()
                print("Stop command sent.")
            except Exception as stop_error:
                print("Stop command failed: {}".format(stop_error))
                print("Use physical emergency stop or cut power if needed.")

    finally:
        robot.disconnect()


if __name__ == "__main__":
    main()
