#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import time
from pymycobot.mycobot import MyCobot


# ==================== 测试参数 ====================

PORT = "/dev/ttyUSB0"
BAUDRATE = 1000000

JOINT_ID = 1
ANGLE_STEP = -5.0
SPEED = 10

TIMEOUT = 20.0
POLL_INTERVAL = 0.2

# 至少发生这么大的角度变化，才认为检测到了实际运动
MOVEMENT_THRESHOLD = 0.3

# 最终目标角度误差要求
POSITION_TOLERANCE = 1.0

# 连续稳定判定
STABILITY_THRESHOLD = 0.15
STABLE_COUNT_REQUIRED = 3

# 开发阶段软件限位，不代表机械臂真实硬件限位
JOINT_LIMITS = {
    1: (-90.0, 90.0),
    2: (-60.0, 60.0),
    3: (-90.0, 90.0),
    4: (-90.0, 90.0),
    5: (-90.0, 90.0),
    6: (-90.0, 90.0)
}


# ==================== 辅助函数 ====================

def validate_angles(angles):
    """检查关节角度反馈是否合法。"""
    if not isinstance(angles, (list, tuple)):
        return False

    if len(angles) != 6:
        return False

    try:
        for angle in angles:
            if angle is None:
                return False
            float(angle)
    except (TypeError, ValueError):
        return False

    return True


def safe_stop(mc):
    """异常情况下尝试停止机械臂。"""
    print("\nAttempting to stop the robot...")

    try:
        result = mc.stop()
        print("Stop command sent. Return value: {}".format(result))
    except Exception as exc:
        print("WARNING: Stop command failed: {}".format(exc))
        print("If necessary, cut off the controller power physically.")


# ==================== 主测试程序 ====================

def main():

    mc = None
    motion_detected = False
    direction_correct = False
    passed = False

    try:
        print("=" * 60)
        print("J1 Reverse Motion Feedback Test - Version 2")
        print("=" * 60)

        print("\nConnecting to myCobot...")

        mc = MyCobot(PORT, BAUDRATE)

        # 通过实际读取确认串口通信正常
        initial_angles = mc.get_angles()

        if not validate_angles(initial_angles):
            raise RuntimeError(
                "Invalid joint angle feedback: {}".format(initial_angles)
            )

        initial_angles = [float(x) for x in initial_angles]

        print("Controller communication: OK")

        # 检查机械臂上电状态
        power_status = mc.is_power_on()
        print("Power status: {}".format(power_status))

        if power_status != 1:
            raise RuntimeError("Robot is not powered on.")

        # 检查运动状态
        moving_status = mc.is_moving()
        print("Initial moving status: {}".format(moving_status))

        if moving_status != 0:
            raise RuntimeError("Robot is not stationary.")

        # 获取当前关节角度
        initial_angle = initial_angles[JOINT_ID - 1]

        # 动态计算目标角度
        target_angle = initial_angle + ANGLE_STEP

        lower_limit, upper_limit = JOINT_LIMITS[JOINT_ID]

        if not lower_limit <= target_angle <= upper_limit:
            raise RuntimeError(
                "Target angle {:.2f} exceeds software limit [{:.2f}, {:.2f}]"
                .format(target_angle, lower_limit, upper_limit)
            )

        # 构造完整的六关节目标角度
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

        print("\nPlease confirm the movement area is clear.")
        input("Press ENTER to start the motion test...")

        print("\nSending motion command...")

        # send_angle 默认不等待运动完成，返回 None 也属于正常情况
        send_result = mc.send_angle(
            JOINT_ID,
            target_angle,
            SPEED
        )

        print("send_angle returned: {}".format(send_result))
        print("\nMonitoring motion feedback...")
        print("-" * 90)

        start_time = time.monotonic()

        previous_angle = initial_angle
        stable_count = 0
        last_stable_angle = None

        final_angle = initial_angle
        final_error = abs(target_angle - initial_angle)
        final_moving_status = -1
        final_in_position = -1

        while True:

            elapsed = time.monotonic() - start_time

            if elapsed > TIMEOUT:
                print("\nTIMEOUT: Motion test exceeded {:.1f} seconds."
                      .format(TIMEOUT))
                break

            # 读取实际关节角度
            angles = mc.get_angles()

            if not validate_angles(angles):
                raise RuntimeError(
                    "Invalid angle feedback: {}".format(angles)
                )

            angles = [float(x) for x in angles]

            current_angle = angles[JOINT_ID - 1]

            # 读取运动状态
            moving_status = mc.is_moving()

            if moving_status not in (0, 1):
                raise RuntimeError(
                    "Invalid moving status: {}".format(moving_status)
                )

            # 读取控制器到位状态，仅用于观察，不参与 PASS 判定
            try:
                in_position = mc.is_in_position(target_angles, 0)

                if in_position not in (-1, 0, 1):
                    in_position = -1

            except Exception as exc:
                print("WARNING: is_in_position query failed: {}".format(exc))
                in_position = -1

            # 计算角度变化与目标误差
            angle_change = current_angle - initial_angle
            error = abs(target_angle - current_angle)

            # 判断实际运动是否达到检测阈值
            progress = angle_change * (1 if ANGLE_STEP > 0 else -1)

            if progress >= MOVEMENT_THRESHOLD:
                motion_detected = True

            # 判断是否朝正确方向运动
            if motion_detected:
                direction_correct = progress > 0

            # 记录最新状态
            final_angle = current_angle
            final_error = error
            final_moving_status = moving_status
            final_in_position = in_position

            print(
                "Time: {:5.2f}s | "
                "J1: {:7.2f} deg | "
                "Change: {:+6.2f} deg | "
                "Moving: {} | "
                "In-position: {} | "
                "Error: {:.2f} deg".format(
                    elapsed,
                    current_angle,
                    angle_change,
                    moving_status,
                    in_position,
                    error
                ),
                flush=True
            )

            # 只有停止且误差满足要求时，才开始稳定性计数
            if (
                moving_status == 0
                and error <= POSITION_TOLERANCE
                and motion_detected
                and direction_correct
            ):

                if last_stable_angle is None:
                    stable_count = 1

                elif abs(current_angle - last_stable_angle) <= STABILITY_THRESHOLD:
                    stable_count += 1

                else:
                    stable_count = 1

                last_stable_angle = current_angle

            else:
                stable_count = 0
                last_stable_angle = None

            # 连续三次稳定，才判定通过
            if stable_count >= STABLE_COUNT_REQUIRED:
                print("\nTarget position confirmed stable.")
                passed = True
                break

            previous_angle = current_angle

            time.sleep(POLL_INTERVAL)

        # ==================== 测试结果 ====================

        print("\n" + "=" * 60)
        print("TEST SUMMARY")
        print("=" * 60)

        print("Initial angle: {:.2f} deg".format(initial_angle))
        print("Target angle: {:.2f} deg".format(target_angle))
        print("Final angle: {:.2f} deg".format(final_angle))

        actual_movement = final_angle - initial_angle

        print("Actual movement: {:+.2f} deg".format(actual_movement))
        print("Position error: {:.2f} deg".format(final_error))

        print("Motion detected: {}".format(motion_detected))
        print("Correct direction: {}".format(direction_correct))
        print("Final moving status: {}".format(final_moving_status))
        print("Final in-position status: {}".format(final_in_position))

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
