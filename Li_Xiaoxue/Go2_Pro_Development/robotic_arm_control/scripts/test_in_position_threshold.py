#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Read-only test for myCobot 280 in-position threshold.

No motion commands are sent.
"""

import time
from pymycobot.mycobot import MyCobot


PORT = "/dev/ttyUSB0"
BAUDRATE = 1000000

JOINT_ID = 1

TEST_OFFSETS = [
    5.0, 5.5, 6.0, 6.5, 7.0, 7.5, 8.0
]

REPEAT_COUNT = 3


def main():
    mc = None

    try:
        print("Connecting to myCobot 280...")

        mc = MyCobot(PORT, BAUDRATE)
        time.sleep(1)

        if mc.is_controller_connected() != 1:
            raise RuntimeError("Controller connection failed.")

        if mc.is_power_on() != 1:
            raise RuntimeError("Robot power is not ON.")

        angles = mc.get_angles()

        if angles is None or len(angles) != 6:
            raise RuntimeError("Invalid joint angles.")

        if mc.is_moving() != 0:
            raise RuntimeError("Robot is not stopped.")

        current_angle = angles[JOINT_ID - 1]

        print("\n========== Threshold Test ==========")
        print("Joint:", JOINT_ID)
        print("Current angle:", current_angle)
        print("No motion commands will be sent.")
        print("====================================")

        for offset in TEST_OFFSETS:

            target = list(angles)
            target[JOINT_ID - 1] = current_angle + offset

            results = []

            for _ in range(REPEAT_COUNT):
                result = mc.is_in_position(target, 0)
                results.append(result)
                time.sleep(0.15)

            print(
                "Offset: +{:5.2f} deg | "
                "Results: {}".format(offset, results)
            )

        print("\nThreshold test completed.")

    except Exception as e:
        print("Test failed:", e)

    finally:
        if mc is not None:
            mc.close()
            print("Serial connection closed.")


if __name__ == "__main__":
    main()
