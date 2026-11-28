#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import time
from pymycobot.mycobot import MyCobot


# ==================== 参数配置 ====================

PORT = "/dev/ttyUSB0"
BAUDRATE = 1000000

JOINT_ID = 1
ANGLE_STEP = -5.0
SPEED = 10

TIMEOUT = 20.0
POLL_INTERVAL = 0.2

QUERY_RETRIES = 3
RETRY_INTERVAL = 0.15
MAX_FAILED_CYCLES = 5

MOVEMENT_THRESHOLD = 0.3
POSITION_TOLERANCE = 1.0

STABILITY_THRESHOLD = 0.15
STABLE_COUNT_REQUIRED = 3

JOINT_LIMITS = {
    1: (-90.0, 90.0),
    2: (-60.0, 60.0),
    3: (-90.0, 90.0),
    4: (-90.0, 90.0),
    5: (-90.0, 90.0),
    6: (-90.0, 90.0)
}


# ==================== 数据验证 ====================

def validate_angles(angles):

    if not isinstance(angles, (list, tuple)):
        return False

    if len(angles) != 6:
        return False

    try:
        values = [float(x) for x in angles]

        for value in values:
            if value != value or abs(value) == float("inf"):
                return False

    except (TypeError, ValueError):
        return False

    return True


# ==================== 串口查询重试 ====================

def query_angles(mc):

    for attempt in range(1, QUERY_RETRIES + 1):

        try:
            angles = mc.get_angles()

            if validate_angles(angles):
                return [float(x) for x in angles]

            print(
                "WARNING: get_angles returned invalid data "
                "({}/{})".format(attempt, QUERY_RETRIES)
            )

        except Exception as exc:

            print(
                "WARNING: get_angles exception "
                "({}/{}): {}".format(
                    attempt, QUERY_RETRIES, exc
                )
            )

        if attempt < QUERY_RETRIES:
            time.sleep(RETRY_INTERVAL)

    return None


def query_moving(mc):

    for attempt in range(1, QUERY_RETRIES + 1):

        try:
            status = mc.is_moving()

            if status in (0, 1):
                return status

            print(
                "WARNING: is_moving returned invalid data "
                "({}/{}): {}".format(
                    attempt, QUERY_RETRIES, status
                )
            )

        except Exception as exc:

            print(
                "WARNING: is_moving exception "
                "({}/{}): {}".format(
                    attempt, QUERY_RETRIES, exc
                )
            )

        if attempt < QUERY_RETRIES:
            time.sleep(RETRY_INTERVAL)

    return None


# ==================== 安全停止 ====================

def safe_stop(mc):

    print("\nAttempting to stop the robot...")

    try:
        result = mc.stop()
        print("Stop command sent. Return value: {}".format(result))

    except Exception as exc:
        print("WARNING: Stop command failed: {}".format(exc))
        print("If necessary, cut off controller power physically.")


# ==================== 主程序 ====================

def main():

    mc = None

    motion_detected = False
    direction_correct = False
    passed = False

    try:

        print("=" * 60)
        print("J1 Reverse Motion Feedback Test - Version 3")
        print("=" * 60)

        print("\nConnecting to myCobot...")

        mc = MyCobot(PORT, BAUDRATE)

        # 初始角度读取
        initial_angles = query_angles(mc)

        if initial_angles is None:
            raise RuntimeError(
                "Unable to obtain initial joint angles."
            )

        print("Controller communication: OK")

        # 检查上电状态
        power_status = mc.is_power_on()

        print("Power status: {}".format(power_status))

        if power_status != 1:
            raise RuntimeError("Robot is not powered on.")

        # 检查初始运动状态
        moving_status = query_moving(mc)

        print("Initial moving status: {}".format(moving_status))

        if moving_status != 0:
            raise RuntimeError("Robot is not stationary.")

        # 计算目标角度
        initial_angle = initial_angles[JOINT_ID - 1]
        target_angle = initial_angle + ANGLE_STEP

        lower, upper = JOINT_LIMITS[JOINT_ID]

        if not lower <= target_angle <= upper:
            raise RuntimeError("Target exceeds software joint limit.")

        target_angles = initial_angles[:]
        target_angles[JOINT_ID - 1] = target_angle

        print("\nTest configuration:")
        print("Joint ID: J{}".format(JOINT_ID))
        print("Initial angle: {:.2f} deg".format(initial_angle))
        print("Target angle: {:.2f} deg".format(target_angle))
        print("Angle step: {:+.2f} deg".format(ANGLE_STEP))
        print("Speed: {}".format(SPEED))
        print("Timeout: {:.1f} s".format(TIMEOUT))

        print("\nTarget joint angles:")
        print(["{:.2f}".format(x) for x in target_angles])

        input("\nPress ENTER to start the motion test...")

        print("\nSending motion command...")

        result = mc.send_angle(
            JOINT_ID,
            target_angle,
            SPEED
        )

        print("send_angle returned: {}".format(result))

        # 给控制器留出开始执行指令的时间
        time.sleep(0.3)

        print("\nMonitoring motion feedback...")
        print("-" * 90)

        start_time = time.monotonic()

        stable_count = 0
        last_stable_angle = None
        failed_cycles = 0

        final_angle = initial_angle
        final_error = abs(target_angle - initial_angle)
        final_moving_status = -1

        while True:

            elapsed = time.monotonic() - start_time

            if elapsed >= TIMEOUT:
                print("\nTIMEOUT: Motion test exceeded {:.1f}s."
                      .format(TIMEOUT))
                break

            # 分别读取角度和运动状态
            angles = query_angles(mc)
            moving_status = query_moving(mc)

            # 本轮查询不完整时，跳过本轮，不立即判定失败
            if angles is None or moving_status is None:

                failed_cycles += 1
                stable_count = 0
                last_stable_angle = None

                print(
                    "WARNING: Feedback cycle failed "
                    "({}/{})".format(
                        failed_cycles, MAX_FAILED_CYCLES
                    )
                )

                if failed_cycles >= MAX_FAILED_CYCLES:
                    raise RuntimeError(
                        "Too many consecutive feedback failures."
                    )

                time.sleep(POLL_INTERVAL)
                continue

            failed_cycles = 0

            current_angle = angles[JOINT_ID - 1]

            angle_change = current_angle - initial_angle
            error = abs(target_angle - current_angle)

            # 运动方向归一化
            progress = (
                angle_change if ANGLE_STEP > 0
                else -angle_change
            )

            if progress >= MOVEMENT_THRESHOLD:
                motion_detected = True

            if motion_detected:
                direction_correct = progress > 0

            final_angle = current_angle
            final_error = error
            final_moving_status = moving_status

            print(
                "Time: {:5.2f}s | "
                "J1: {:7.2f} deg | "
                "Change: {:+6.2f} deg | "
                "Moving: {} | "
                "Error: {:.2f} deg".format(
                    elapsed,
                    current_angle,
                    angle_change,
                    moving_status,
                    error
                ),
                flush=True
            )

            # 只有运动结束、方向正确、误差合格时才计数
            if (
                moving_status == 0
                and motion_detected
                and direction_correct
                and error <= POSITION_TOLERANCE
            ):

                if last_stable_angle is None:

                    stable_count = 1

                elif (
                    abs(current_angle - last_stable_angle)
                    <= STABILITY_THRESHOLD
                ):

                    stable_count += 1

                else:

                    stable_count = 1

                last_stable_angle = current_angle

            else:

                stable_count = 0
                last_stable_angle = None

            if stable_count >= STABLE_COUNT_REQUIRED:

                print("\nTarget position confirmed stable.")
                passed = True
                break

            time.sleep(POLL_INTERVAL)

        # ==================== 结果 ====================

        print("\n" + "=" * 60)
        print("TEST SUMMARY")
        print("=" * 60)

        print("Initial angle: {:.2f} deg".format(initial_angle))
        print("Target angle: {:.2f} deg".format(target_angle))
        print("Final angle: {:.2f} deg".format(final_angle))

        print(
            "Actual movement: {:+.2f} deg".format(
                final_angle - initial_angle
            )
        )

        print("Position error: {:.2f} deg".format(final_error))
        print("Motion detected: {}".format(motion_detected))
        print("Correct direction: {}".format(direction_correct))
        print("Final moving status: {}".format(final_moving_status))
        print("Required stable samples: {}".format(
            STABLE_COUNT_REQUIRED
        ))

        print("-" * 60)

        if passed:
            print("RESULT: PASSED")
        else:
            print("RESULT: FAILED")
            safe_stop(mc)

        print("=" * 60)

        return 0 if passed else 1

    except KeyboardInterrupt:

        print("\nTest interrupted by user.")

        if mc is not None:
            safe_stop(mc)

        return 1

    except Exception as exc:

        print("\nERROR: {}".format(exc))

        if mc is not None:
            safe_stop(mc)

        return 1


if __name__ == "__main__":
    sys.exit(main())
