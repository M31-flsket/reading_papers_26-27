
# Stage 02 — Robotic Arm Control Interface Development

## 1. 阶段概述

本阶段基于 Stage 01 已经完成的串口通信和基础控制功能，进一步完善 Yahboom JetCobot AI 机械臂的控制接口，验证六个关节的独立运动能力，并排查控制过程中发现的异常。

本阶段主要工作：

1. 完善六轴角度读取和运动控制。
2. 对 J1–J6 六个关节进行小范围正反方向运动测试。
3. 验证运动状态反馈、运动完成判断和超时处理。
4. 检查 SDK 的指令编码、数据传输和反馈解析机制。
5. 排查 J4、J5、J6 正方向运动提前停止的问题。
6. 检查伺服使能、控制器错误信息和编码器反馈。
7. 实现夹爪基本开合控制。
8. 验证夹爪状态读取和运动状态反馈。
9. 为后续运动学建模和 ROS 集成做好准备。

本阶段仍然采用独立控制方式，不修改原厂 ROS 工作空间，也不进行 Go2 机器狗集成。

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

### 2.3 项目目录

自主开发项目：

```text
~/robotic_arm_control/
```

原厂 ROS 工作空间：

```text
~/jetcobot_ws/
```

注意：自主项目与原厂 ROS 工作空间分开管理，不直接修改原厂控制程序。

---

## 3. 六轴关节独立运动测试

### 3.1 测试目的

分别测试 J1–J6 六个关节的小范围正方向和反方向运动，验证：

- 目标角度是否能够正确发送；
- 关节是否按照预期方向运动；
- 实际角度反馈是否发生变化；
- 运动状态是否能够正确反馈；
- 运动结束后实际角度与目标角度之间的误差。

### 3.2 测试程序

通用单关节运动测试程序：

```text
scripts/test_joint_motion_universal.py
```

运行示例：

```bash
python3 scripts/test_joint_motion_universal.py --joint 2 --step -3 --speed 10
```

参数说明：

- `--joint`：关节编号，范围为 1–6。
- `--step`：相对于当前角度的运动增量，单位为度。
- `--speed`：运动速度参数。

测试程序直接使用 `pymycobot` 的 `MyCobot.send_angle()` 接口发送关节角度指令。

### 3.3 测试判据

本阶段采用以下测试标准：

1. 实际角度变化至少达到 0.3°。
2. 实际运动方向与目标方向一致。
3. 最终 `is_moving()` 返回 0。
4. 最终目标角度误差不超过 1°。
5. 连续三次反馈角度相邻变化不超过 0.15°。

其中：

```text
angle_error = abs(target_angle - final_angle)
```

`send_angle()` 返回 `None` 是当前 SDK 的正常行为，因为该指令默认不等待执行结果。

`is_in_position()` 不作为本阶段的 PASS 判据。其位置判断阈值较宽松，不能替代 1° 精度的角度误差判断。

### 3.4 测试结果

| 关节 | 正方向 | 反方向 | 当前结论 |
|---|---|---|---|
| J1 | PASS | PASS | 正常 |
| J2 | PASS | PASS | 正常 |
| J3 | PASS | PASS | 正常 |
| J4 | FAIL | PASS | 正方向提前停止 |
| J5 | FAIL | PASS | 正方向提前停止 |
| J6 | FAIL | PASS | 正方向提前停止 |

J1–J3 的正反方向小范围运动均通过测试。

J4–J6 的反方向运动均通过测试，但正方向运动出现提前停止现象。

---

## 4. J4–J6 正方向运动提前停止问题

### 4.1 问题现象

在对 J4、J5、J6 进行正方向小范围运动测试时，观察到：

- 机械臂能够接收运动指令；
- 关节确实发生了实际运动；
- 运动过程比较平滑；
- 没有观察到明显抖动或卡顿；
- 但实际角度没有达到目标角度；
- 运动状态提前变为 `0`；
- 关节停止后，角度反馈保持稳定。

反方向运动测试则能够正常完成。

因此，当前问题具有明显的方向差异：

**J4–J6 正方向提前停止，反方向能够正常完成小范围运动。**

### 4.2 J4 测试记录

J4 正方向测试曾进行多次。

| 测试 | 初始角度 | 目标角度 | 最终角度 | 实际变化 | 结果 |
|---|---:|---:|---:|---:|---|
| 1 | -1.40° | 1.60° | 0.08° | +1.48° | FAIL |
| 2 | 0.08° | 3.08° | 1.58° | +1.50° | FAIL |
| 3 | 1.58° | 4.58° | 3.16° | +1.58° | FAIL |
| 4 | 3.16° | 6.16° | 4.74° | +1.58° | FAIL |

测试中，J4 正方向运动通常在约 1.48°–1.58° 的角度反馈变化后停止。

部分测试中 `is_moving()` 从开始就返回 0，另一些测试中也出现运动状态反馈与实际运动不完全一致的情况。

J4 反方向测试：

```text
Initial angle: 6.76°
Target angle: 3.76°
Final angle: 2.90°
Actual change: -3.86°
Error: 0.86°
```

反方向测试通过。

需要注意：之后一次独立状态读取曾得到 J4 为 5.97°，期间角度变化原因尚未确认。

### 4.3 J5 测试记录

J5 正方向测试：

```text
Initial angle: -0.61°
Target angle: 2.39°
Final angle: 1.31°
Actual change: +1.92°
Error: 1.08°
```

运动状态曾从 1 变为 0，角度最终保持在 1.31°。

测试未达到 1° 的目标误差要求，因此判定 FAIL。

J5 反方向测试：

```text
Initial angle: 1.31°
Target angle: -1.69°
Final angle: -0.87°
Actual change: -2.18°
Error: 0.82°
```

反方向测试通过。

### 4.4 J6 测试记录

J6 正方向测试：

```text
Initial angle: -45.87°
Target angle: -42.87°
Final angle: -44.47°
Actual change: +1.40°
Error: 1.60°
```

运动状态从 1 变为 0，随后角度保持不变。

测试未达到目标角度，判定 FAIL。

J6 反方向测试：

```text
Initial angle: -44.47°
Target angle: -47.47°
Final angle: -46.75°
Actual change: -2.28°
Error: 0.72°
```

反方向测试通过。

### 4.5 当前问题结论

目前可以确认：

1. J4–J6 的正方向运动存在提前停止现象。
2. J4–J6 的反方向小范围运动能够通过测试。
3. 运动过程中没有观察到明显抖动或卡顿。
4. 反馈角度在停止后能够保持稳定。
5. 不能仅凭当前数据认定机械限位、伺服损坏、串口故障或 SDK 方向编码错误。

**当前根因尚未确定，问题保留，后续需要结合伺服内部反馈、编码器换算关系及对应固件资料继续分析。**

在问题解决之前，不进行 J4–J6 的重复正方向运动测试，也不进行多关节协调运动测试。

---

## 5. pymycobot SDK 源码排查

为了排除 Python SDK 的指令处理问题，对当前安装的 `pymycobot 3.4.6` 进行了源码检查。

### 5.1 send_angle() 指令

SDK 源码：

```python
def send_angle(self, id, degree, speed):
    self.calibration_parameters(
        class_name=self.__class__.__name__,
        id=id,
        angle=degree,
        speed=speed
    )
    return self._mesg(
        ProtocolCode.SEND_ANGLE,
        id,
        [self._angle2int(degree)],
        speed
    )
```

角度转换：

```python
def _angle2int(self, angle):
    return int(angle * 100)
```

结论：

- 角度采用 100 倍整数形式发送；
- 正负号得到保留；
- MyCobot 分支的参数校验没有发现 J4–J6 特殊角度修正；
- 未发现针对 J4–J6 的独立指令分支。

### 5.2 指令数据编码

普通 MyCobot 通信帧结构：

```text
FE FE LEN GENRE DATA FA
```

其中：

- `FE FE`：帧头；
- `LEN`：数据长度；
- `GENRE`：命令类型；
- `DATA`：指令数据；
- `FA`：帧尾。

角度数据采用有符号 16 位大端序编码：

```python
struct.pack(">h", data)
```

例如：

```text
+300 -> 01 2C
-300 -> FE D4
```

未发现正负号在编码过程中被统一转换或丢弃。

### 5.3 串口写入机制

SDK 的 `_write()` 在串口发送前执行：

```python
self._serial_port.reset_input_buffer()
self._serial_port.write(command)
self._serial_port.flush()
```

发送前会清空输入缓冲区。

这一行为可能丢弃尚未读取的旧反馈，但目前没有证据证明它导致了 J4–J6 正方向运动提前停止。

### 5.4 返回数据处理

SDK 的 `_read()` 负责读取串口数据并识别协议帧。

角度数据采用有符号 16 位整数解析：

```python
struct.unpack(">h", data)[0]
```

随后通过：

```python
round(_int / 100.0, 3)
```

转换为角度值。

没有发现 J4、J5、J6 独立的角度符号转换逻辑。

### 5.5 SDK 排查结论

目前没有在 `send_angle()`、角度编码、数据组帧和角度反馈解析中发现明显的 J4–J6 特殊处理错误。

但这不代表已经排除控制器固件、伺服驱动或硬件层面的异常。

---

## 6. 控制器和伺服状态诊断

创建并运行：

```text
scripts/diagnose_servo_status.py
```

该程序用于读取控制器和伺服状态，不发送运动指令。

### 6.1 诊断结果

| 诊断项目 | 返回值 | 结果 |
|---|---:|---|
| Controller connection | 1 | 正常 |
| Robot power status | 1 | 正常 |
| All-servo enable | 1 | 全部使能 |
| J1 servo enable | 1 | 使能 |
| J2 servo enable | 1 | 使能 |
| J3 servo enable | 1 | 使能 |
| J4 servo enable | 1 | 使能 |
| J5 servo enable | 1 | 使能 |
| J6 servo enable | 1 | 使能 |
| Controller error information | 0 | 未报告错误 |

### 6.2 READ_NEXT_ERROR 诊断

进一步检查了 SDK 中的 `read_next_error()` 接口。

协议命令编号：

```text
READ_NEXT_ERROR = 21
```

SDK 源码中涉及的状态映射：

```text
0: No abnormality
1: Communication disconnected
2: Unstable communication
3: Servo abnormality
```

源码检查确认，该接口会等待控制器返回数据，并通过七字节数据解析逻辑处理结果。

实际读取结果：

```text
===== READ NEXT ERROR =====
Raw result: [0, 0, 0, 0, 0, 0, 0]
Decoded error status: [0, 0, 0, 0, 0, 0, 0]
No abnormality reported.
Serial port closed.
```

结论：

控制器通过该接口没有报告通信或伺服异常。

但错误状态全部为 0，不能证明所有硬件和伺服内部状态都正常，也不能排除未被该接口报告的异常。

---

## 7. 编码器反馈检查

创建并运行：

```text
scripts/read_encoder_feedback.py
```

该程序用于读取六轴角度和编码器原始值，不发送运动指令。

### 7.1 读取结果

```text
GET ANGLES:
[0.7, 0.0, 0.35, -0.87, -0.87, -44.12]

GET ALL ENCODERS:
[2040, 2048, 2052, 2058, 2058, 2550]

J4 ENCODER:
2058

J5 ENCODER:
2058

J6 ENCODER:
2550
```

### 7.2 SDK 接口检查

SDK 提供：

```python
get_encoder(joint_id)
get_encoders()
```

对应协议码：

```text
GET_ENCODER  = 0x3B
GET_ENCODERS = 0x3D
```

返回的编码器数据采用有符号 16 位大端序解析。

### 7.3 数据一致性

单轴读取与六轴批量读取结果：

| 关节 | 单轴读取 | 批量读取对应位置 | 是否一致 |
|---|---:|---:|---|
| J4 | 2058 | 2058 | 是 |
| J5 | 2058 | 2058 | 是 |
| J6 | 2550 | 2550 | 是 |

结论：

- 单轴读取与批量读取结果一致；
- 当前没有发现编码器读取接口之间的数据不一致；
- 编码器原始值与角度反馈能够同时读取。

但目前尚未确认：

- 编码器原始值的机械零点；
- 每度角度对应的编码器计数；
- 各关节的编码器方向映射；
- 编码器原始值与实际机械角度之间的完整换算关系。

因此，不能直接根据原始计数的大小判断关节实际运动方向。

---

## 8. 原厂 ROS 程序检查

为了明确自主 SDK 控制与原厂 ROS 控制之间的关系，对原厂 ROS 工作空间进行了源码检查。

工作空间：

```text
~/jetcobot_ws/
```

检查内容包括：

- `sync_plan.py`
- `sync_plan_origin.py`
- `sync_plan_gripper.py`
- URDF 关节定义；
- MoveIt 控制器配置；
- MoveIt 启动文件。

### 8.1 sync_plan.py

该程序订阅：

```text
joint_states
```

并将收到的关节状态转换后，通过：

```python
mc.send_radians(data_list, 80)
```

发送给机械臂。

其中 J6 存在约 45° 的角度偏移处理。

### 8.2 URDF

URDF 中定义了六个旋转关节：

```text
1_Joint
2_Joint
3_Joint
4_Joint
5_Joint
6_Joint
```

各关节具有自己的旋转轴和角度限制。

URDF 描述的是机械结构和运动学关系，不包含完整的编码器原始计数转换参数。

### 8.3 MoveIt 配置

当前检查到的 MoveIt 启动文件默认：

```xml
<arg name="moveit_controller_manager" default="fake" />
```

即默认采用 Fake Controller，而不是真实机械臂控制器。

因此，不能将默认 Fake Controller 发布的 `joint_states` 直接当作机械臂真实编码器反馈。

### 8.4 当前结论

目前的六轴单关节测试直接调用：

```python
MyCobot.send_angle()
```

不经过 ROS、MoveIt 或 `sync_plan.py`。

因此，当前发现的 J4–J6 异常不能直接归因于 ROS MoveIt 的 Fake Controller。

原厂 ROS 程序保持不变。

---

## 9. 夹爪控制接口验证

### 9.1 测试目的

在完成 SDK 接口检查后，开始验证 myCobot 280 两指夹爪的基本控制能力。

主要验证：

- 夹爪开合控制指令；
- 夹爪开合数值与实际动作之间的关系；
- 夹爪反馈值读取；
- 夹爪运动状态读取；
- 运动结束后的反馈稳定性。

### 9.2 SDK 接口检查

检查了当前 `pymycobot 3.4.6` 中的夹爪接口。

#### set_gripper_value()

```python
set_gripper_value(gripper_value, speed, gripper_type=None)
```

参数：

| Parameter | Description |
|---|---|
| `gripper_value` | 夹爪控制值，范围 0–100 |
| `speed` | 运动速度，范围 1–100 |
| `gripper_type` | 夹爪类型，可选参数 |

源码中可选类型：

| Type | Description |
|---|---|
| 1 | Adaptive gripper |
| 3 | Parallel gripper |
| 4 | Flexible gripper |

本项目当前按照原厂程序的调用方式，使用默认夹爪类型参数进行测试。

#### get_gripper_value()

读取夹爪当前反馈值。

```python
get_gripper_value(gripper_type=None)
```

当前实测能够返回数值型反馈。

#### is_gripper_moving()

读取夹爪运动状态：

```text
0: Not moving
1: Moving
-1: Error
```

#### set_gripper_state()

接口形式：

```python
set_gripper_state(flag, speed, _type_1=None)
```

源码中定义：

```text
0: Open
1: Close
254: Release
```

本阶段的实际开合测试主要采用 `set_gripper_value()`，没有将 `set_gripper_state()` 作为主要测试接口。

### 9.3 原厂程序检查

检查了原厂文件：

```text
~/jetcobot_ws/src/jetcobot_utils/src/jetcobot_utils/grasp_controller.py
```

其中使用：

```python
def open_gripper(self, delay=0):
    self.mc.set_gripper_value(100, 50)
    if delay > 0:
        sleep(delay)

def close_gripper(self, delay=0):
    self.mc.set_gripper_value(20, 50)
    if delay > 0:
        sleep(delay)
```

由原厂程序可以确认：

- `set_gripper_value(100, 50)` 用于打开夹爪；
- `set_gripper_value(20, 50)` 用于闭合夹爪。

另外，原厂 `gripper_test.py` 也使用了：

```python
mc.set_gripper_value(100, 50)
mc.set_gripper_value(40, 50)
```

本项目只检查了上述原厂源码，没有执行原厂抓取程序。

### 9.4 初始状态读取

创建并运行夹爪状态读取程序，得到：

```text
===== GRIPPER STATUS =====
Gripper value: 43
Gripper moving: 0
Serial port closed.
```

说明当前能够正常读取夹爪反馈值和运动状态。

### 9.5 夹爪打开测试

测试程序：

```text
scripts/test_gripper_control.py
```

第一次小幅度打开测试：

| Parameter | Value |
|---|---:|
| Initial Value | 43 |
| Target Value | 50 |
| Speed | 20 |
| Final Value | 48 |

测试输出：

```text
===== GRIPPER CONTROL TEST =====
Initial value: 43
Initial moving: 0
Target value: 50
Speed: 20

Value: 45 | Moving: 1
Value: 48 | Moving: 0
Value: 48 | Moving: 0
Value: 48 | Moving: 0

RESULT: PASS
Serial port closed.
```

随后再次执行相同测试：

```text
Initial value: 48
Initial moving: 0
Target value: 50
Speed: 20

Value: 48 | Moving: 0
Value: 48 | Moving: 0
Value: 48 | Moving: 0

RESULT: PASS
Serial port closed.
```

第二次测试反馈值没有发生变化，说明原测试程序的容差判据可能在没有实际运动时也判定 PASS。

因此，后续调整了测试程序，增加实际反馈变化判据。

### 9.6 夹爪打开方向验证

将测试目标调整为：

```python
TARGET_VALUE = 60
SPEED = 20
```

测试结果：

```text
===== GRIPPER MOVEMENT TEST =====
Initial value: 48
Initial moving: 0
Target value: 60
Speed: 20

Value: 51 | Moving: 1
Value: 58 | Moving: 0
Value: 58 | Moving: 0
Value: 58 | Moving: 0

Initial value: 48
Final value: 58
Total feedback change: 10
RESULT: PASS
Serial port closed.
```

实际观察：夹爪有明显打开动作。

测试结论：

- 反馈值从 48 增加到 58；
- `Moving` 从 0 变为 1，随后恢复为 0；
- 实际夹爪出现明显打开动作；
- 最终反馈值与目标值误差为 2。

**Result: Gripper opening test passed.**

### 9.7 夹爪闭合方向验证

将测试目标调整为：

```python
TARGET_VALUE = 45
SPEED = 20
```

测试结果：

```text
===== GRIPPER MOVEMENT TEST =====
Initial value: 58
Initial moving: 0
Target value: 45
Speed: 20

Value: 57 | Moving: 1
Value: 46 | Moving: 1
Value: 46 | Moving: 0
Value: 46 | Moving: 0
Value: 46 | Moving: 0

Initial value: 58
Final value: 46
Total feedback change: 12
RESULT: PASS
Serial port closed.
```

实际观察：夹爪有明显闭合动作。

测试结论：

- 反馈值从 58 降低到 46；
- `Moving` 从 0 变为 1，随后恢复为 0；
- 实际夹爪出现明显闭合动作；
- 最终反馈值与目标值误差为 1。

**Result: Gripper closing test passed.**

### 9.8 夹爪控制阶段性结论

目前已经验证：

1. `get_gripper_value()` 能够读取夹爪反馈值。
2. `is_gripper_moving()` 能够读取夹爪运动状态。
3. `set_gripper_value()` 能够控制夹爪打开。
4. `set_gripper_value()` 能够控制夹爪闭合。
5. 反馈值增大对应本次实测的打开方向。
6. 反馈值减小对应本次实测的闭合方向。
7. 反馈值变化与实际观察到的夹爪动作基本一致。

本阶段已经完成夹爪基本开合控制验证。

但尚未验证：

- 0 和 100 两个端点的实际运动范围；
- 夹持力和不同物体负载下的表现；
- 不同速度下的运动性能；
- 重复开合定位精度；
- 长时间运行稳定性。

本阶段没有调用 `init_gripper()` 或 `set_gripper_calibration()`。

---

## 10. 当前阶段开发进度

### 10.1 已完成

- [x] 六轴角度读取接口检查。
- [x] 六轴独立运动测试。
- [x] J1–J3 正反方向运动测试。
- [x] J4–J6 反方向运动测试。
- [x] J4–J6 正方向异常复现。
- [x] 运动状态反馈和超时判据检查。
- [x] `send_angle()` 源码检查。
- [x] 角度编码和协议组帧检查。
- [x] 串口数据读取和反馈解析检查。
- [x] 控制器连接、电源和伺服使能检查。
- [x] 控制器错误信息读取。
- [x] `read_next_error()` 诊断。
- [x] 六轴编码器反馈读取。
- [x] 单轴和批量编码器读取一致性检查。
- [x] 原厂 ROS 与 MoveIt 配置检查。
- [x] 夹爪控制接口源码检查。
- [x] 夹爪初始状态读取。
- [x] 夹爪小范围打开测试。
- [x] 夹爪小范围闭合测试。
- [x] 夹爪运动状态反馈验证。

### 10.2 尚未完成

- [ ] J4–J6 正方向提前停止问题的根因定位。
- [ ] J4–J6 正方向运动问题的修复和重新验证。
- [ ] 夹爪完整行程测试。
- [ ] 夹爪夹持力与负载测试。
- [ ] 夹爪重复定位精度测试。
- [ ] 完整控制 Driver 的接口整合。
- [ ] 六轴多关节协调运动测试。
- [ ] 完整控制接口异常处理和测试整理。

注意：在 J4–J6 正方向异常没有解决之前，不进行多关节协调运动测试。

---

## 11. 当前问题与风险记录

| 编号 | 问题 | 当前状态 |
|---|---|---|
| P01 | J4 正方向运动提前停止 | 未解决 |
| P02 | J5 正方向运动提前停止 | 未解决 |
| P03 | J6 正方向运动提前停止 | 未解决 |
| P04 | 编码器原始值与机械角度换算关系未知 | 待研究 |
| P05 | 伺服内部反馈及保护机制尚未完全明确 | 待研究 |
| P06 | 夹爪完整开合行程尚未验证 | 待测试 |
| P07 | 夹爪夹持力和负载能力尚未验证 | 待测试 |
| P08 | 多关节协调控制尚未完成验证 | 待测试 |

### 安全注意事项

1. 不在机械臂运动过程中用手阻挡关节或连杆。
2. 运动测试前清空机械臂工作范围。
3. 确保能够立即切断控制箱电源。
4. J4–J6 异常未解决之前，不重复进行正方向测试。
5. 不进行 J4–J6 多关节协调运动。
6. 不随意调用伺服校准接口。
7. 不调用 `set_servo_calibration()` 或其他会修改零点的接口。
8. 不随意调用 `set_gripper_calibration()`。
9. 不在夹爪运动时用手阻挡或接触夹爪。
10. 不随意调用 `init_gripper()`。
11. 不修改原厂 ROS 工作空间中的控制程序。

---

## 12. 下一步开发计划

### Step 1：完善机械臂控制 Driver

将已经验证的功能逐步整合到自主 Driver 中：

- 六轴角度读取；
- 单关节运动控制；
- 关节限位检查；
- 运动状态读取；
- 夹爪开合控制；
- 夹爪状态读取；
- 异常处理与超时机制。

### Step 2：继续排查 J4–J6 正方向异常

结合编码器反馈、伺服内部状态和机械结构资料，进一步分析 J4–J6 正方向提前停止问题。

在根因确认和修复之前，不进行重复正方向运动测试或多关节协调运动。

### Step 3：完善夹爪控制

在现有开合测试基础上，逐步验证：

- 更大范围的开合行程；
- 夹爪不同速度下的动作表现；
- 反馈值与实际开合程度的关系；
- 夹持负载和重复定位表现。

### Step 4：进入 Stage 03

开始机械臂运动学建模：

- 机械结构分析；
- 关节坐标系定义；
- DH 参数建立；
- 正运动学；
- 逆运动学；
- 末端执行器位姿计算。

---

## 13. 阶段总结

Stage 02 已经完成了六轴独立运动测试、底层控制接口排查和夹爪基本开合控制验证。

目前测试确认：

- J1、J2、J3 正反方向小范围运动正常；
- J4、J5、J6 反方向小范围运动正常；
- J4、J5、J6 正方向运动存在提前停止现象；
- 控制器连接、电源、伺服使能和错误诊断接口没有报告异常；
- 编码器单轴和批量读取结果一致；
- SDK 源码检查尚未发现明显的 J4–J6 特殊指令编码问题；
- 夹爪打开和闭合控制均已完成实际动作验证；
- 夹爪反馈值变化与实际开合动作基本一致。

目前尚未完成 J4–J6 正方向异常的根因定位和修复，也尚未完成夹爪完整行程、负载及重复定位测试。

多关节协调控制仍未开展。

**因此，Stage 02 当前属于部分完成状态。**

本阶段形成的测试记录、源码排查结果和夹爪控制接口验证结果，将作为后续运动学建模、控制接口整合及整机集成的基础。
