#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Read-only encoder feedback test for myCobot 280.

Reads:
1. Joint angles
2. All six encoder values
3. Individual encoder values of J4, J5 and J6

No motion commands are sent.
"""

import argparse
import sys
import time

from pymycobot import MyCobot


DEFAULT_PORT = "/dev/ttyUSB0"
DEFAULT_BAUDRATE = 1000000

CHECK_JOINTS = [4, 5, 6]


def print_result(label, result):
    print("\n[{}]".format(label))
    print("  Raw result: {!r}".format(result))

    if result is None:
        print("  Status: No response")
    elif isinstance(result, list) and len(result) == 0:
        print("  Status: Empty response")
    else:
        print("  Status: Received")


def main():
    parser = argparse.ArgumentParser(
        description="Read-only myCobot encoder feedback"
    )

    parser.add_argument(
        "--port",
        default=DEFAULT_PORT
    )

    parser.add_argument(
        "--baud",
        type=int,
        default=DEFAULT_BAUDRATE
    )

    args = parser.parse_args()

    mc = None

    print("=" * 55)
    print("myCobot 280 - Encoder Feedback Test")
    print("=" * 55)
    print("Port     : {}".format(args.port))
    print("Baudrate : {}".format(args.baud))
    print("Motion   : DISABLED")
    print("=" * 55)

    try:
        mc = MyCobot(
            args.port,
            args.baud,
            timeout=0.1
        )

        time.sleep(0.5)

        angles = mc.get_angles()
        print_result("GET ANGLES", angles)

        encoders = mc.get_encoders()
        print_result("GET ALL ENCODERS", encoders)

        for joint_id in CHECK_JOINTS:
            result = mc.get_encoder(joint_id)

            print_result(
                "J{} ENCODER".format(joint_id),
                result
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
                    print("[WARNING] {}".format(exc))

    print("\nDiagnostic completed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
