
#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import time
import argparse
from pymycobot.mycobot import MyCobot


# ==================== 设备配置 ====================

PORT = "/dev/ttyUSB0"
BAUDRATE = 1000000

# 开发阶段保守软件限位，不代表机械臂实际硬件限位
JOINT_LIMITS = {
    1: (-90.0, 90.0),
    2: (-60.0, 60.0),
    3: (-90.0, 90.0),
    4: (-90.0, 90.0),
    5: (-90.0, 90.0),
    6: (-90.0, 90.0)
}


# ==================== 测试参数 ====================

TIMEOUT = 20.0
POLL_INTERVAL = 0.2

QUERY_RETRIES = 3
RETRY_INTERVAL = 0.15
MAX_FAILED_CYCLES = 5

MOVEMENT_THRESHOLD = 0.3
POSITION_TOLERANCE = 1.0

STABILITY_THRESHOLD = 0.15
STABLE_COUNT_REQUIRED = 3


# ==================== 命令行参数 ====================

def parse_arguments():

    parser = argparse.ArgumentParser(
        description="Generic myCobot joint motion feedback test"
    )

    parser.add_argument(
        "--joint",
        type=int,
        default=2,
        choices=range(1, 7),
        help="Joint ID: 1-6 (default: 2)"
    )

    parser.add_argument(
        "--step",
        type=float,
        default=3.0,
        help="Relative motion angle in degrees (default: +3)"
    )

    parser.add_argument(
        "--speed",
        type=int,
        default=10,
        help="Motion speed: 1-100 (default: 10)"
    )

    return parser.parse_args()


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
                "WARNING: get_angles invalid data "
                "({}/{})".format(attempt, QUERY_RETRIES)
            )

        except Exception as exc:

            print(
                "WARNING: get_angles exception "
                "({}/{}): {}".format(attempt, QUERY_RETRIES, exc)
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
                "WARNING: is_moving invalid data "
                "({}/{}): {}".format(attempt, QUERY_RETRIES, status)
            )

        except Exception as exc:

            print(
                "WARNING: is_moving exception "
                "({}/{}): {}".format(attempt, QUERY_RETRIES, exc)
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


# ==================== 主测试程序 ====================

def main():

    args = parse_arguments()

    joint_id = args.joint
    angle_step = args.step
    speed = args.speed

    mc = None
    command_sent = False

    motion_detected = False
    direction_correct = False
    passed = False

    try:

        print("=" * 65)
        print("myCobot Generic Joint Motion Feedback Test")
        print("=" * 65)

        if angle_step == 0:
            raise ValueError("Angle step cannot be zero.")

        if not 1 <= speed <= 100:
            raise ValueError("Speed must be between 1 and 100.")

        print("\nTest parameters:")
        print("Joint: J{}".format(joint_id))
        print("Angle step: {:+.2f} deg".format(angle_step))
        print("Speed: {}".format(speed))

        print("\nConnecting to myCobot...")

        mc = MyCobot(PORT, BAUDRATE)

        # 读取初始角度
        initial_angles = query_angles(mc)

        if initial_angles is None:
            raise RuntimeError("Unable to read initial joint angles.")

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
        initial_angle = initial_angles[joint_id - 1]
        target_angle = initial_angle + angle_step

        lower, upper = JOINT_LIMITS[joint_id]

        if not lower <= target_angle <= upper:
            raise RuntimeError(
                "Target {:.2f} exceeds J{} software limit [{:.2f}, {:.2f}]"
                .format(target_angle, joint_id, lower, upper)
            )

        # 构造完整目标角度数组
        target_angles = initial_angles[:]
        target_angles[joint_id - 1] = target_angle

        print("\nInitial joint angles:")
        print(["{:.2f}".format(x) for x in initial_angles])

        print("\nTarget joint angles:")
        print(["{:.2f}".format(x) for x in target_angles])

        print("\nInitial J{} angle: {:.2f} deg".format(
            joint_id, initial_angle
        ))

        print("Target J{} angle: {:.2f} deg".format(
            joint_id, target_angle
        ))

        print("\nSafety check:")
        print("- Keep the robot movement area clear.")
        print("- Keep hands away from joints and links.")
        print("- Ensure controller power can be cut off immediately.")

        input("\nPress ENTER to start the motion test...")

        # 发送运动指令
        print("\nSending motion command...")

        result = mc.send_angle(
            joint_id,
            target_angle,
            speed
        )

        command_sent = True

        print("send_angle returned: {}".format(result))

        time.sleep(0.3)

        print("\nMonitoring motion feedback...")
        print("-" * 95)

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
                print("\nTIMEOUT: Motion exceeded {:.1f}s.".format(TIMEOUT))
                break

            # 查询实际角度和运动状态
            angles = query_angles(mc)
            moving_status = query_moving(mc)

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

            current_angle = angles[joint_id - 1]

            angle_change = current_angle - initial_angle
            error = abs(target_angle - current_angle)

            # 将正反方向统一转换为正向进度
            progress = (
                angle_change if angle_step > 0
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
                "J{}: {:7.2f} deg | "
                "Change: {:+6.2f} deg | "
                "Moving: {} | "
                "Error: {:.2f} deg".format(
                    elapsed,
                    joint_id,
                    current_angle,
                    angle_change,
                    moving_status,
                    error
                ),
                flush=True
            )

            # 最终位置和稳定性判定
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

        # ==================== 测试结果 ====================

        print("\n" + "=" * 65)
        print("TEST SUMMARY")
        print("=" * 65)

        print("Joint ID: J{}".format(joint_id))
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

        print("-" * 65)

        if passed:
            print("RESULT: PASSED")
        else:
            print("RESULT: FAILED")

            if command_sent:
                safe_stop(mc)

        print("=" * 65)

        return 0 if passed else 1

    except KeyboardInterrupt:

        print("\nTest interrupted by user.")

        if mc is not None and command_sent:
            safe_stop(mc)

        return 1

    except Exception as exc:

        print("\nERROR: {}".format(exc))

        if mc is not None and command_sent:
            safe_stop(mc)

        return 1


if __name__ == "__main__":
    sys.exit(main())

