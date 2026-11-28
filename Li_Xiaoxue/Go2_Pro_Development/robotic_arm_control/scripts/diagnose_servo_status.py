#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Read-only diagnostic tool for Yahboom JetCobot / myCobot 280.

Checks:
1. Controller connection
2. Robot power status
3. All-servo enable status
4. Individual servo enable status (J1-J6)
5. Controller error information

This script does NOT send any motion commands.
"""

import argparse
import sys
import time

from pymycobot import MyCobot


DEFAULT_PORT = "/dev/ttyUSB0"
DEFAULT_BAUDRATE = 1000000


def read_item(label, func):
    """Execute one read-only query and report its result."""
    print("\n[CHECK] {}".format(label))

    try:
        result = func()
        print("[RESULT] {}".format(result))
        return result

    except Exception as exc:
        print("[ERROR] {}: {}".format(label, exc))
        return None


def main():
    parser = argparse.ArgumentParser(
        description="Read-only myCobot servo diagnostic"
    )

    parser.add_argument(
        "--port",
        default=DEFAULT_PORT,
        help="Serial port (default: {})".format(DEFAULT_PORT)
    )

    parser.add_argument(
        "--baud",
        type=int,
        default=DEFAULT_BAUDRATE,
        help="Serial baudrate (default: {})".format(DEFAULT_BAUDRATE)
    )

    args = parser.parse_args()

    mc = None

    print("=" * 55)
    print("myCobot 280 - Read-only Servo Diagnostic")
    print("=" * 55)

    print("Serial port : {}".format(args.port))
    print("Baudrate    : {}".format(args.baud))
    print("Motion      : DISABLED")
    print("=" * 55)

    try:
        print("\n[CONNECT] Opening serial connection...")

        mc = MyCobot(
            args.port,
            args.baud,
            timeout=0.1
        )

        print("[CONNECT] Serial connection opened.")

        # Allow the controller a short time to respond.
        time.sleep(0.5)

        # 1. Controller connection
        read_item(
            "Controller connection",
            mc.is_controller_connected
        )

        # 2. Robot power
        read_item(
            "Robot power status",
            mc.is_power_on
        )

        # 3. All servo enable status
        read_item(
            "All-servo enable status",
            mc.is_all_servo_enable
        )

        # 4. Individual servo enable status
        for joint_id in range(1, 7):
            read_item(
                "J{} servo enable".format(joint_id),
                lambda jid=joint_id: mc.is_servo_enable(jid)
            )

        # 5. Controller error information
        read_item(
            "Controller error information",
            mc.get_error_information
        )

    except Exception as exc:
        print("\n[FATAL ERROR] {}".format(exc))
        return 1

    finally:
        if mc is not None:
            serial_port = getattr(mc, "_serial_port", None)

            if serial_port is not None:
                try:
                    if serial_port.is_open:
                        serial_port.close()
                        print("\n[CLEANUP] Serial port closed.")
                except Exception as exc:
                    print("[WARNING] Failed to close serial port: {}".format(exc))

    print("\n" + "=" * 55)
    print("Diagnostic completed.")
    print("=" * 55)

    return 0


if __name__ == "__main__":
    sys.exit(main())
