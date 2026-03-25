# OpenArmX 工作区独立部署指南

本工作区 (`openarmx_ws`) 已完全独立于 Gen2Humanoid，可直接复制到真机使用。

## 包含内容

```
openarmx_ws/
├── src/
│   ├── openarmx_shadow/       # 遥操作 + 动作回放
│   │   ├── openarm_ik/        # IK 求解器 (已内置)
│   │   │   └── assets/        # MuJoCo 模型 + 网格
│   │   └── ...
│   └── openarmx_description/  # URDF + RViz 配置
├── motions/                   # 预制动作 (9 个 pkl)
├── requirements.txt           # Python 依赖
├── play_all_motions.sh        # 动作回放脚本
└── DEPLOY.md                  # 本文档
```

## 真机部署步骤

### 1. 复制工作区

```bash
# 在开发机打包
cd ~/Desktop/Gen2Humanoid
tar czf openarmx_ws.tar.gz openarmx_ws/

# 传输到真机
scp openarmx_ws.tar.gz user@robot:/home/user/

# 在真机解压
ssh user@robot
tar xzf openarmx_ws.tar.gz
cd openarmx_ws
```

### 2. 安装 Python 依赖

```bash
# 使用系统 Python (非 conda)
pip3 install -r requirements.txt
```

### 3. 编译 ROS2 工作区

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/local_setup.bash
```

### 4. 测试动作回放 (RViz)

```bash
# 播放单个动作
ros2 launch openarmx_shadow playback.launch.py \
  motion_file:=$(pwd)/motions/clapping_hands.pkl \
  loop:=true speed:=1.0

# 或播放全部 9 个动作
bash play_all_motions.sh 6
```

### 5. 实时遥操作 (Quest 3)

```bash
# 启动硬件控制器
ros2 launch openarmx_bringup openarm.bimanual.launch.py \
  right_can_interface:=can2 \
  left_can_interface:=can3 \
  robot_controller:=forward_position_controller

# 启动 rosbridge (另一终端)
ros2 launch rosbridge_server rosbridge_websocket_launch.xml

# 启动遥操作节点 (另一终端)
ros2 run openarmx_shadow teleop_node
```

## 依赖说明

| 依赖 | 说明 |
|------|------|
| ROS2 Humble | 基础框架 |
| `mujoco` | IK 求解器使用 |
| `numpy`, `scipy` | 数值计算 |
| `openarmx_description` | 机器人模型 (已包含) |

**注意**：`openarm_ik` 已内置于 `openarmx_shadow`，无需额外安装。

## 动作文件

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

## 故障排查

| 问题 | 解决 |
|------|------|
| `No module named 'mujoco'` | `pip3 install mujoco` |
| RViz 模型白色 | 重新编译 `openarmx_description` |
| 找不到 motion_file | 使用绝对路径 |
