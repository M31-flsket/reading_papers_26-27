#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Real-time monitor for myCobot 280.
Read-only monitoring. No motion commands are sent.
Compatible with Python 3.6.
"""

from pymycobot.mycobot import MyCobot
import time
import math


PORT = "/dev/ttyUSB0"
BAUDRATE = 1000000

REFRESH_INTERVAL = 1.0


def is_valid_list(data, expected_length):
    """Check whether returned data is a valid numeric list."""
    if not isinstance(data, (list, tuple)):
        return False

    if len(data) != expected_length:
        return False

    for value in data:
        if not isinstance(value, (int, float)):
            return False
        if not math.isfinite(float(value)):
            return False

    return True


def read_safely(func):
    """Read one item and return None if an exception occurs."""
    try:
        return func()
    except Exception as e:
        return None


def format_status(value, true_text, false_text):
    if value is None:
        return "N/A"

    if value == 1:
        return true_text

    if value == 0:
        return false_text

    return "UNKNOWN ({})".format(value)


def main():
    mc = None
    total_reads = 0
    successful_reads = 0

    print("Connecting to myCobot 280...")

    try:
        mc = MyCobot(PORT, BAUDRATE)
        time.sleep(1)

        connected = mc.is_controller_connected()

        print("Controller connected: {}".format(connected))

        if not connected:
            print("Controller communication failed.")
            return

        print("\nReal-time monitoring started.")
        print("Refresh interval: {} second(s)".format(
            REFRESH_INTERVAL
        ))
        print("Press Ctrl+C to stop.\n")

        while True:
            start_time = time.time()

            angles = read_safely(mc.get_angles)
            coords = read_safely(mc.get_coords)
            moving = read_safely(mc.is_moving)
            power = read_safely(mc.is_power_on)

            total_reads += 1

            angles_valid = is_valid_list(angles, 6)
            coords_valid = is_valid_list(coords, 6)
            moving_valid = moving in (0, 1)
            power_valid = power in (0, 1)

            read_ok = (
                angles_valid
                and coords_valid
                and moving_valid
                and power_valid
            )

            if read_ok:
                successful_reads += 1

            success_rate = (
                successful_reads / float(total_reads) * 100.0
            )

            print("=" * 65)
            print("Time: {}".format(
                time.strftime("%Y-%m-%d %H:%M:%S")
            ))
            print("Read count: {}".format(total_reads))

            if angles_valid:
                print("Joint angles (degrees):")
                for i, angle in enumerate(angles, 1):
                    print("  J{}: {:8.2f}".format(i, angle))
            else:
                print("Joint angles: READ FAILED ({})".format(
                    angles
                ))

            if coords_valid:
                print("End-effector coordinates:")
                print("  X: {:8.2f} mm".format(coords[0]))
                print("  Y: {:8.2f} mm".format(coords[1]))
                print("  Z: {:8.2f} mm".format(coords[2]))
                print("  RX: {:8.2f} deg".format(coords[3]))
                print("  RY: {:8.2f} deg".format(coords[4]))
                print("  RZ: {:8.2f} deg".format(coords[5]))
            else:
                print("End-effector coordinates: READ FAILED")

            print("Robot moving: {}".format(
                format_status(moving, "MOVING", "STOPPED")
            ))

            print("Robot power: {}".format(
                format_status(power, "ON", "OFF")
            ))

            print("Read success rate: {:.1f}% ({}/{})".format(
                success_rate,
                successful_reads,
                total_reads
            ))

            if not read_ok:
                print("WARNING: Some state data is invalid.")

            print("=" * 65)

            elapsed = time.time() - start_time
            sleep_time = REFRESH_INTERVAL - elapsed

            if sleep_time > 0:
                time.sleep(sleep_time)

    except KeyboardInterrupt:
        print("\nMonitoring stopped by user.")

    except Exception as e:
        print("\nMonitoring error: {}".format(e))

    finally:
        if mc is not None:
            try:
                mc.close()
                print("Serial connection closed.")
            except Exception as e:
                print("Failed to close serial connection: {}".format(e))

        if total_reads > 0:
            print("\n========== Monitoring Summary ==========")
            print("Total reads: {}".format(total_reads))
            print("Successful reads: {}".format(successful_reads))
            print("Success rate: {:.1f}%".format(
                successful_reads / float(total_reads) * 100.0
            ))
            print("=========================================")


if __name__ == "__main__":
    main()
