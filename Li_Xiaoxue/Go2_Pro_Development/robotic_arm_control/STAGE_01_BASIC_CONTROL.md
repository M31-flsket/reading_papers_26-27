
# Stage 01 — Basic Communication, State Reading and Joint Control

## 1. 阶段概述

本阶段基于 Yahboom JetCobot AI 平台和 Elephant Robotics myCobot 280 for Arduino 六自由度机械臂，建立自主机械臂控制开发环境，并完成基础通信、状态读取和单关节运动测试。

本阶段主要目标：

1. 检查 Jetson Nano 原厂系统和机械臂控制环境。
2. 验证 pymycobot SDK 与机械臂之间的串口通信。
3. 建立自主 Python 控制项目。
4. 实现机械臂基本状态读取。
5. 编写自定义机械臂 Driver。
6. 完成第一次单关节小范围运动测试。

本阶段采用 Python 独立控制方式，不修改原厂 ROS 工作空间，也不进行 Go2 机器狗集成。

---

## 2. 硬件与软件环境

### 2.1 硬件

| Hardware | Configuration |
|---|---|
| Robotic Arm | Yahboom JetCobot AI |
| Robot Model | myCobot 280 for Arduino |
| Manufacturer | Elephant Robotics |
| Degrees of Freedom | 6 |
| End Effector | Two-finger gripper |
| Main Controller | NVIDIA Jetson Nano B01 |
| Power Supply | DC 12V, 60W |
| Communication | USB Serial |
| Serial Port | `/dev/ttyUSB0` |
| Baudrate | `1000000` |

### 2.2 软件

| Component | Version / Configuration |
|---|---|
| Operating System | Ubuntu 18.04.6 LTS |
| Kernel | Linux 4.9.253-tegra |
| Architecture | aarch64 |
| Python | 3.6.9 |
| ROS | ROS Melodic |
| pymycobot | 3.4.6 |
| OpenCV | Original system environment |

### 2.3 开发环境

- Windows PC
- Visual Studio Code
- VS Code Remote - SSH
- Jetson Nano remote development

通过 SSH 和 VS Code Remote - SSH，可以直接在 Windows 电脑上编辑和运行 Jetson Nano 中的 Python 程序。

---

## 3. 原厂系统检查

### 3.1 原厂 ROS 工作空间

原厂 ROS 工作空间：

```text
~/jetcobot_ws/
```

检查到的主要功能包：

| Package | Function |
|---|---|
| `jetcobot_ctrl` | 机械臂控制 |
| `jetcobot_description` | 机械臂模型描述 |
| `jetcobot_moveit` | MoveIt 相关功能 |
| `jetcobot_moveit_config` | MoveIt 配置 |
| `jetcobot_grasp` | 抓取功能 |
| `jetcobot_visual` | 视觉相关功能 |
| `jetcobot_color_follow` | 颜色跟踪 |
| `jetcobot_face_follow` | 人脸跟踪 |

### 3.2 原厂控制程序检查

检查了原厂手柄控制程序 `yahboom_joy.py`，确认其使用：

```python
from pymycobot.mycobot import MyCobot

mc = MyCobot('/dev/ttyUSB0', 1000000)
```

原厂程序通过 pymycobot SDK 与机械臂控制器通信。

本项目保留原厂系统和驱动，不直接修改原厂控制程序。

---

## 4. 自主控制项目建立

### 4.1 项目目录

自主开发项目位于：

```text
~/robotic_arm_control/
```

Stage 01 建立的主要目录结构：

```text
robotic_arm_control/
├── README.md
├── robot/
│   ├── __init__.py
│   └── mycobot_driver.py
└── scripts/
    ├── test_connection.py
    ├── read_robot_state.py
    ├── test_driver.py
    └── test_joint_motion.py
```

### 4.2 软件架构

项目采用分层设计：

| Layer | Responsibility |
|---|---|
| Hardware | myCobot 280 robotic arm |
| SDK | pymycobot serial communication |
| Driver | Custom low-level robot driver |
| Scripts | Connection, state reading and motion tests |
| ROS | Future robot communication and system integration |
| Application | Future motion planning, vision and grasping |

### 4.3 自定义 Driver

文件：

```text
robot/mycobot_driver.py
```

自定义驱动类：

```python
MyCobotDriver
```

当前已经实现的主要接口：

| Method | Function |
|---|---|
| `connect()` | Connect to the robot controller |
| `disconnect()` | Close serial communication |
| `is_connected()` | Check controller connection |
| `get_angles()` | Read six joint angles |
| `get_coords()` | Read end-effector coordinates |
| `is_moving()` | Read robot motion status |
| `is_power_on()` | Check robot power status |
| `get_robot_state()` | Read complete robot state |
| `check_joint_limit()` | Check software joint limits |
| `send_angle()` | Control a single joint |

针对 SDK 偶尔返回 `None` 的情况，增加了关节角度和运动状态读取重试机制。

运动控制部分增加了软件关节限位、速度参数检查和运动状态检查。

### 4.4 软件关节限位

当前自主 Driver 采用以下较保守的软件安全限位：

```python
JOINT_LIMITS = {
    1: (-90, 90),
    2: (-60, 60),
    3: (-90, 90),
    4: (-90, 90),
    5: (-90, 90),
    6: (-90, 90)
}
```

这些数值是本项目当前采用的软件限位，不代表机械臂的全部硬件运动范围。

---

## 5. 基础通信测试

### 5.1 测试程序

```text
scripts/test_connection.py
```

使用接口：

```python
mc = MyCobot("/dev/ttyUSB0", 1000000)
connected = mc.is_controller_connected()
```

### 5.2 测试结果

```text
Connecting to myCobot 280...
Controller connection status: 1
Serial connection closed.
```

### 5.3 测试结论

控制器连接状态返回 `1`，说明 Jetson Nano 能够通过串口与机械臂控制器建立通信。

**Result: Serial communication successful.**

---

## 6. 机械臂状态读取

### 6.1 测试程序

```text
scripts/read_robot_state.py
```

通过 pymycobot SDK 读取：

- 控制器连接状态；
- 六个关节角度；
- 末端执行器坐标；
- 机械臂运动状态；
- 机械臂电源状态。

### 6.2 测试结果

最近一次状态读取结果：

```text
Controller connected: 1

Joint angles (degrees):
[7.47, -0.52, -0.35, -0.96, 0.26, -45.87]

End-effector coordinates:
[61.3, -56.9, 409.1, -92.64, -45.83, -80.36]

Robot moving: 0
Robot power on: 1
```

### 6.3 测试结论

能够成功读取机械臂的基本状态信息，包括六轴角度、末端坐标、运动状态和电源状态。

**Result: Robot state reading successful.**

---

## 7. 自定义 Driver 验证

### 7.1 测试程序

```text
scripts/test_driver.py
```

### 7.2 测试内容

通过自定义 `MyCobotDriver` 完成：

- 串口连接；
- 控制器状态检查；
- 关节角度读取；
- 末端坐标读取；
- 运动状态读取；
- 电源状态读取；
- 串口断开。

### 7.3 测试结论

自定义 Driver 的基础通信和状态读取接口能够正常工作。

针对 SDK 偶尔返回 `None` 的情况，已在部分读取操作中加入重试处理。

**Result: Custom driver basic functions validated.**

---

## 8. 单关节运动测试

### 8.1 测试目的

通过单关节小范围运动，初步验证机械臂的运动控制链路。

本阶段选择 J1 进行第一次运动测试。

### 8.2 测试程序

```text
scripts/test_joint_motion.py
```

### 8.3 测试参数

| Parameter | Value |
|---|---:|
| Joint ID | J1 |
| Initial Angle | 7.47° |
| Target Angle | 12.47° |
| Commanded Angle Change | +5° |
| Speed | 10 |

### 8.4 测试输出

```text
Connecting to myCobot 280...
Robot controller connected.

========== Motion Test ==========
Joint: 1
Current angle: 7.47
Target angle: 12.469999999999999
Angle change: 5
Speed: 10
=================================

Starting motion...
Joint 1 current angle: 7.47
Joint 1 target angle: 12.47
Movement speed: 10

Waiting for joint movement...
Joint movement detected.
Target position reached and stable.

========== Motion Result ==========
Target angle: 12.469999999999999
Final angle: 11.51
Angle error: 0.96
===================================
Serial connection closed.
```

### 8.5 测试结果分析

| Item | Result |
|---|---:|
| Initial Angle | 7.47° |
| Target Angle | 12.47° |
| Final Angle | 11.51° |
| Actual Angle Change | +4.04° |
| Position Error | 0.96° |
| Movement Detected | Yes |
| Position Stability Check | Passed |

当前程序采用以下条件判断目标位置：

```python
abs(target_angle - current_angle) <= 1.0
```

并要求连续三次满足该误差条件。

本次测试中，最终角度误差为 0.96°，符合当前程序设定的位置容差。

需要注意：这只说明机械臂到达目标位置附近，并通过了当前的位置容差检查，不代表已经实现高精度定位控制。

**Result: J1 small-angle motion test successful.**

---

## 9. 当前阶段开发进度

### 9.1 已完成

- [x] Jetson Nano SSH 远程连接。
- [x] Windows 与 Jetson 网络连接。
- [x] VS Code Remote - SSH 连接。
- [x] 原厂 ROS 工作空间检查。
- [x] 原厂机械臂控制程序分析。
- [x] pymycobot SDK 安装与接口检查。
- [x] 串口通信测试。
- [x] 机械臂基本状态读取。
- [x] 自定义 Python Driver 基础实现。
- [x] J1 单关节小范围运动测试。

### 9.2 尚未完成

- [ ] 六轴完整独立运动测试。
- [ ] J4–J6 正方向运动异常排查。
- [ ] 夹爪开合控制。
- [ ] 运动学建模。
- [ ] 多关节协调控制。
- [ ] ROS 集成。
- [ ] 视觉识别与自主抓取。

---

## 10. 安全注意事项

机械臂运动测试期间需要注意：

1. 运动前确认机械臂周围没有障碍物。
2. 测试过程中手不要放在关节、连杆和夹爪附近。
3. 初期采用小角度、低速度测试。
4. 运动指令发送前检查机械臂状态。
5. 软件限位不能代替硬件限位和物理急停。
6. 发生异常时，应使用物理急停或切断控制箱电源。
7. 不在机械臂通电时用手阻挡或转动关节。

---

## 11. 下一阶段开发计划

Stage 01 完成基础通信、状态读取和初次单关节运动验证后，进入 Stage 02。

Stage 02 主要工作：

1. 完善六轴角度读取和运动控制。
2. 测试 J1–J6 六个关节正反方向运动。
3. 验证运动状态反馈和运动完成判断。
4. 检查 SDK 指令编码与反馈解析。
5. 排查 J4–J6 正方向运动提前停止的问题。
6. 实现夹爪开合控制和状态反馈。

后续阶段将逐步开展运动学建模、轨迹规划、ROS 集成和视觉抓取。

---

## 12. 阶段总结

Stage 01 完成了 myCobot 280 自主控制开发的基础工作。

从原厂系统检查开始，完成了 Jetson Nano 远程开发环境搭建、pymycobot SDK 验证、自定义 Python Driver 编写、机械臂状态读取，以及 J1 单关节 5° 小范围运动测试。

目前已经初步建立了：

```text
Jetson Nano
    ↓
pymycobot SDK
    ↓
Custom Python Driver
    ↓
myCobot 280
```

这一基础控制链路。

本阶段为后续六轴独立控制、夹爪控制、运动学建模和 ROS 集成提供了基础。

**Stage 01 Completed — Basic Communication, State Reading and Joint Motion Validation.**
