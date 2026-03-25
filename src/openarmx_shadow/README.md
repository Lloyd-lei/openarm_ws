# OpenArmX Shadow Mode 使用指南

## 概述

`openarmx_shadow` 是 OpenArmX 双臂机器人的遥操作系统，支持两种工作模式：

- **实时遥操作**：Meta Quest 3 通过 rosbridge 发送 SMPL-X 身体数据，实时控制机器人
- **离线回放**：加载预先生成的动作文件 (.pkl)，在 RViz 中回放

IK 求解基于 `openarm_ik` 包（MuJoCo Jacobian IK + 三层安全保护）。

---

## 目录结构

```
openarmx_shadow/
  openarmx_shadow/
    config.py              # 所有可调参数
    ik_bridge.py           # MuJoCo 18关节 <-> ROS2 2x8关节 映射
    tracker.py             # 状态机 (clutch / 超时 / 增益渐入 / 归位)
    teleop_node.py         # 实时遥操作节点
    motion_player_node.py  # 离线动作回放节点
  openarm_ik/              # IK 求解器 (已内置，无需外部依赖)
    assets/                # MuJoCo XML + 网格文件
    config.py              # IK 参数
    retargeter.py          # 重定向核心
    solver.py              # Jacobian IK
  launch/
    teleop.launch.py       # 实时遥操作 launch
    playback.launch.py     # 离线回放 launch (纯 RViz，无硬件)
    playback_sim.launch.py # 离线回放 launch (fake hardware + ros2_control)
```

**注意**: `openarm_ik` 已内置于本包，真机部署无需 Gen2Humanoid 仓库。

---

## 快速开始

### 环境准备

```bash
cd /path/to/openarmx_ws

# 安装 Python 依赖 (首次)
pip3 install -r requirements.txt

# 编译 (首次或代码改动后)
source /opt/ros/humble/setup.bash
colcon build --symlink-install

# 加载环境
source install/local_setup.bash
```

> 如果 conda 环境干扰了编译，先执行：
> ```bash
> export PATH="/usr/bin:/usr/local/bin:$(echo $PATH | tr ':' '\n' | grep -v conda | tr '\n' ':')"
> ```

---

## 模式一：离线动作回放

### 播放单个动作

```bash
# 动作文件在 openarmx_ws/motions/ 目录下
ros2 launch openarmx_shadow playback.launch.py \
  motion_file:=$(pwd)/motions/clapping_hands.pkl \
  loop:=true \
  speed:=1.0
```

参数说明：
| 参数 | 默认值 | 说明 |
|------|--------|------|
| `motion_file` | (必填) | `.pkl` 动作文件路径 |
| `loop` | `true` | 循环播放 |
| `speed` | `1.0` | 播放速度倍率 (2.0 = 双倍速) |
| `start_delay` | `3.0` | 等待 robot_state_publisher 的秒数 |

### 播放全部 9 个动作

```bash
bash play_all_motions.sh       # 默认每个 8 秒
bash play_all_motions.sh 15    # 每个 15 秒
```

### 可用的动作文件

动作文件位于 `openarmx_ws/motions/` 目录：

| 文件名 | 动作 |
|--------|------|
| `clapping_hands.pkl` | 鼓掌 |
| `fold_arms.pkl` | 抱臂 |
| `handshake.pkl` | 握手 |
| `meta_quest_recording.pkl` | Quest 实录 |
| `pointing_forward.pkl` | 向前指 |
| `put_object_down.pkl` | 放下物体 |
| `raise_both_hands.pkl` | 举双手 |
| `reach_and_grab.pkl` | 伸手抓取 |
| `thumbs_up.pkl` | 竖大拇指 |

---

## 模式二：实时遥操作 (Quest 3)

### 步骤 1：启动 ROS2 控制器

```bash
# 仿真模式 (无硬件，RViz 验证)
ros2 launch openarmx_bringup openarm.bimanual.launch.py \
  use_fake_hardware:=true \
  robot_controller:=forward_position_controller

# 真实硬件
ros2 launch openarmx_bringup openarm.bimanual.launch.py \
  right_can_interface:=can2 \
  left_can_interface:=can3 \
  robot_controller:=forward_position_controller
```

### 步骤 2：启动 rosbridge

```bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
```

Quest 3 通过 WebSocket 连接到 `ws://<机器IP>:9090`。

### 步骤 3：启动遥操作节点

```bash
ros2 run openarmx_shadow teleop_node
```

或者用 launch 文件一键启动（robot_state_publisher + teleop_node + RViz）：

```bash
ros2 launch openarmx_shadow teleop.launch.py
```

### Quest 端需要发布的 Topics

| Topic | 类型 | 说明 |
|-------|------|------|
| `/quest3/smplx_body` | `std_msgs/String` | SMPL-X 关键点 JSON (见下方格式) |
| `/quest3/clutch` | `std_msgs/Bool` | 离合器：`true`=控制，`false`=归位 |
| `/quest3/left_gripper` | `std_msgs/Float32` | 左手捏合度 0.0~1.0 |
| `/quest3/right_gripper` | `std_msgs/Float32` | 右手捏合度 0.0~1.0 |

### SMPL-X 关键点 JSON 格式

```json
{
    "left_shoulder":  [x, y, z],
    "right_shoulder": [x, y, z],
    "left_wrist":     [x, y, z],
    "right_wrist":    [x, y, z],
    "left_elbow":     [x, y, z],
    "right_elbow":    [x, y, z]
}
```

坐标系：**SMPL Y-up**（X=右, Y=上, Z=前）。与 `meta_quest_recording` 数据格式一致。

### 手动测试（不需要 Quest）

```bash
# 1. 模拟 clutch 按下
ros2 topic pub /quest3/clutch std_msgs/Bool "data: true" --once

# 2. 模拟一帧身体数据（手臂前伸）
ros2 topic pub /quest3/smplx_body std_msgs/String \
  "data: '{
    \"left_shoulder\":  [0.18, 1.3, 0.0],
    \"right_shoulder\": [-0.18, 1.3, 0.0],
    \"left_wrist\":     [0.18, 1.0, 0.4],
    \"right_wrist\":    [-0.18, 1.0, 0.4],
    \"left_elbow\":     [0.18, 1.15, 0.2],
    \"right_elbow\":    [-0.18, 1.15, 0.2]
  }'" --once

# 3. 模拟 clutch 松开 (机器人自动归位)
ros2 topic pub /quest3/clutch std_msgs/Bool "data: false" --once
```

---

## 安全机制

系统有 **五层安全保护**，从 IK 到硬件层层把关：

| 层级 | 机制 | 说明 |
|------|------|------|
| 1 | 工作空间裁剪 | IK 目标超出可达范围时自动投影到球面边界 |
| 2 | IK 连续性正则化 | 惩罚相邻帧解的跳变，权重 2.0 |
| 3 | SafetyFilter | 硬限制：速度 0.35 rad/frame，加速度 0.15 rad/frame² |
| 4 | Clutch 死人开关 | 松开即停，增益渐入 0.5s 防抖动 |
| 5 | 数据超时冻结 | 0.5s 无数据自动冻结 |

---

## 参数调节

所有参数在 `openarmx_shadow/config.py` 中集中管理：

### 常用调节项

```python
# 控制频率 (与 IK 安全参数匹配，一般不改)
CONTROL_HZ = 30

# Clutch 增益渐入时长 (秒)
# 越长越安全，但延迟感越强
GAIN_RAMP_DURATION = 0.5    # 0.3=快  0.5=推荐  1.0=慢

# 归位速度 (rad/frame)
RETURN_TO_HOME_SPEED = 0.02  # 0.01=慢  0.02=推荐  0.05=快

# 实时平滑系数 (EMA)
# 0.0=无平滑  0.25=推荐  0.5=很平滑但延迟大
IK_REALTIME_SMOOTHING = 0.25

# Home 姿态 (clutch OFF 时的目标姿态)
HOME_POSE_LEFT  = [-1.5708, 0, 0, 0, 0, 0, 0]  # 左臂前伸 90°
HOME_POSE_RIGHT = [ 1.5708, 0, 0, 0, 0, 0, 0]  # 右臂前伸 90°
```

IK 核心参数在 `openarm_ik/config.py`，一般不需要改动。

---

## ROS2 Topic 列表

### 输入 (来自 Quest 3)

| Topic | 类型 | 频率 |
|-------|------|------|
| `/quest3/smplx_body` | `String` | 30Hz |
| `/quest3/clutch` | `Bool` | 事件触发 |
| `/quest3/left_gripper` | `Float32` | 30Hz |
| `/quest3/right_gripper` | `Float32` | 30Hz |

### 输出 (到控制器 / RViz)

| Topic | 类型 | 说明 |
|-------|------|------|
| `/left_forward_position_controller/commands` | `Float64MultiArray` | 左臂 8 DOF (7关节+1夹爪) |
| `/right_forward_position_controller/commands` | `Float64MultiArray` | 右臂 8 DOF |
| `/joint_states` | `JointState` | 16 关节状态 (RViz 可视化) |

---

## 故障排查

| 问题 | 原因 | 解决 |
|------|------|------|
| `No module named 'openarm_ik'` | IK 包未正确安装 | 重新 `colcon build --symlink-install` |
| `No module named 'mujoco'` | mujoco 未安装到系统 Python | `pip install mujoco`（用系统 Python，非 conda） |
| RViz 模型白色/缺失 | openarmx_description 未编译 | `colcon build --packages-select openarmx_description` |
| 动作不动 | clutch 未发送 | 先 pub `/quest3/clutch` `true` |
| 关节抖动 | 平滑系数太低 | 增大 `IK_REALTIME_SMOOTHING` (如 0.3~0.5) |
| 动作延迟大 | 平滑系数太高 | 减小 `IK_REALTIME_SMOOTHING` (如 0.1~0.2) |
