
#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
myCobot 280 - Joint Motion Feedback Test

Test:
1. Real-time joint angle feedback
2. Robot moving status
3. Controller in-position status
4. Final position error and stability

Only one joint is commanded to move.
"""

import time
from pymycobot.mycobot import MyCobot


# ================= Configuration =================

PORT = "/dev/ttyUSB0"
BAUDRATE = 1000000

JOINT_ID = 1
ANGLE_STEP = 5.0
SPEED = 10

TIMEOUT = 20.0
POLL_INTERVAL = 0.2

POSITION_TOLERANCE = 1.0
MOVEMENT_THRESHOLD = 0.3
STABLE_COUNT_REQUIRED = 3

# Conservative software limits
JOINT_LIMITS = {
    1: (-90, 90),
    2: (-60, 60),
    3: (-90, 90),
    4: (-90, 90),
    5: (-90, 90),
    6: (-90, 90)
}


def valid_angles(angles):
    if angles is None or len(angles) != 6:
        return False

    try:
        return all(
            isinstance(value, (int, float))
            for value in angles
        )
    except TypeError:
        return False


def main():
    mc = None
    command_sent = False
    completed = False

    initial_angles = None
    target_angles = None
    final_angles = None

    try:
        print("Connecting to myCobot 280...")

        mc = MyCobot(PORT, BAUDRATE)
        time.sleep(1)

        if mc.is_controller_connected() != 1:
            raise RuntimeError("Controller connection failed.")

        print("Robot controller connected.")

        if mc.is_power_on() != 1:
            raise RuntimeError("Robot power is not confirmed ON.")

        initial_angles = mc.get_angles()

        if not valid_angles(initial_angles):
            raise RuntimeError("Invalid initial joint angles.")

        moving = mc.is_moving()

        if moving != 0:
            raise RuntimeError("Robot is not confirmed stopped.")

        # Construct target using the actual initial pose.
        target_angles = list(initial_angles)

        current_angle = initial_angles[JOINT_ID - 1]
        target_angle = current_angle + ANGLE_STEP

        minimum, maximum = JOINT_LIMITS[JOINT_ID]

        if not minimum <= target_angle <= maximum:
            raise RuntimeError("Target exceeds software joint limits.")

        target_angles[JOINT_ID - 1] = target_angle

        # Verify initial position feedback.
        initial_position_status = mc.is_in_position(
            initial_angles, 0
        )

        if initial_position_status != 1:
            raise RuntimeError(
                "Initial position is not confirmed. "
                "In-position response: {}".format(
                    initial_position_status
                )
            )

        print("\n========== Motion Feedback Test ==========")
        print("Joint ID:", JOINT_ID)
        print("Initial angle: {:.2f}".format(current_angle))
        print("Target angle: {:.2f}".format(target_angle))
        print("Angle step: {:.2f}".format(ANGLE_STEP))
        print("Speed:", SPEED)
        print("Timeout:", TIMEOUT, "seconds")
        print("===========================================\n")

        input(
            "Ensure the motion area is clear. "
            "Press ENTER to start the motion..."
        )

        print("\nSending motion command...")

        # send_angle returning None is normal in this SDK.
        mc.send_angle(JOINT_ID, target_angle, SPEED)
        command_sent = True

        start_time = time.monotonic()

        motion_detected = False
        correct_direction_detected = False
        stable_count = 0

        print("\n========== Real-time Feedback ==========")

        while time.monotonic() - start_time < TIMEOUT:

            elapsed = time.monotonic() - start_time

            current_angles = mc.get_angles()

            if not valid_angles(current_angles):
                raise RuntimeError("Invalid angle feedback.")

            current_joint_angle = current_angles[JOINT_ID - 1]

            moving = mc.is_moving()

            if moving not in (0, 1):
                raise RuntimeError(
                    "Invalid moving status: {}".format(moving)
                )

            in_position = mc.is_in_position(
                target_angles, 0
            )

            if in_position not in (0, 1):
                raise RuntimeError(
                    "Invalid in-position response: {}".format(
                        in_position
                    )
                )

            angle_change = current_joint_angle - current_angle
            position_error = abs(
                target_angle - current_joint_angle
            )

            if abs(angle_change) >= MOVEMENT_THRESHOLD:
                motion_detected = True

            if ANGLE_STEP > 0:
                if angle_change >= MOVEMENT_THRESHOLD:
                    correct_direction_detected = True
            else:
                if angle_change <= -MOVEMENT_THRESHOLD:
                    correct_direction_detected = True

            print(
                "Time: {:5.2f}s | "
                "J{}: {:7.2f} deg | "
                "Change: {:+6.2f} deg | "
                "Moving: {} | "
                "In-position: {} | "
                "Error: {:.2f} deg".format(
                    elapsed,
                    JOINT_ID,
                    current_joint_angle,
                    angle_change,
                    moving,
                    in_position,
                    position_error
                )
            )

            if (
                motion_detected
                and correct_direction_detected
                and moving == 0
                and in_position == 1
                and position_error <= POSITION_TOLERANCE
            ):
                stable_count += 1
            else:
                stable_count = 0

            if stable_count >= STABLE_COUNT_REQUIRED:
                completed = True
                final_angles = current_angles
                print("\n>>> Target position confirmed stable.")
                break

            time.sleep(POLL_INTERVAL)

        print("\n========== Test Result ==========")

        final_angles = mc.get_angles()

        if not valid_angles(final_angles):
            raise RuntimeError("Unable to read final joint angles.")

        final_angle = final_angles[JOINT_ID - 1]
        final_error = abs(target_angle - final_angle)

        print("Initial angle: {:.2f}".format(current_angle))
        print("Target angle: {:.2f}".format(target_angle))
        print("Final angle: {:.2f}".format(final_angle))
        print("Actual movement: {:+.2f}".format(
            final_angle - current_angle
        ))
        print("Position error: {:.2f}".format(final_error))
        print("Motion detected:", motion_detected)
        print("Correct direction:", correct_direction_detected)
        print("Final moving status:", mc.is_moving())
        print("Final in-position status:",
              mc.is_in_position(target_angles, 0))

        if completed:
            print("\nRESULT: PASSED")
        else:
            print("\nRESULT: FAILED - Timeout or target not confirmed.")

        print("=================================")

    except KeyboardInterrupt:
        print("\nTest interrupted by user.")

    except Exception as e:
        print("\nTest error:", e)

    finally:
        if mc is not None:

            if command_sent and not completed:
                try:
                    print("\nSending stop command...")
                    mc.stop()
                except Exception as stop_error:
                    print("Stop command failed:", stop_error)

            mc.close()
            print("Serial connection closed.")


if __name__ == "__main__":
    main()

