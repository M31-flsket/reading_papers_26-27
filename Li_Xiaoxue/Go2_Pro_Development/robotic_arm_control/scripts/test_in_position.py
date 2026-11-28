#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Test myCobot 280 in-position feedback.
Read-only test: does not send any motion commands.
"""

import time
from pymycobot.mycobot import MyCobot


PORT = "/dev/ttyUSB0"
BAUDRATE = 1000000


def main():
    mc = None

    try:
        print("Connecting to myCobot 280...")
        mc = MyCobot(PORT, BAUDRATE)
        time.sleep(1)

        connected = mc.is_controller_connected()

        if connected != 1:
            print("Controller connection failed.")
            return

        print("Robot controller connected.")

        angles = mc.get_angles()

        if angles is None or len(angles) != 6:
            print("Failed to read six joint angles.")
            return

        moving = mc.is_moving()

        if moving != 0:
            print("Robot is not confirmed stopped. Abort test.")
            return

        print("\n========== In-Position Test ==========")
        print("Current joint angles:", angles)
        print("Robot moving:", moving)

        result = mc.is_in_position(angles, 0)

        print("\nIn-position response:", result)

        if result == 1:
            print("RESULT: Controller reports target position reached.")
        elif result == 0:
            print("RESULT: Controller reports target position not reached.")
        elif result == -1:
            print("RESULT: Controller reports an error.")
        else:
            print("RESULT: Unexpected response:", result)

        print("======================================")

    except Exception as e:
        print("Test failed:", e)

    finally:
        if mc is not None:
            mc.close()
            print("\nSerial connection closed.")


if __name__ == "__main__":
    main()
