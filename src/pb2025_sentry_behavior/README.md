# pb2025_sentry_behavior

[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://opensource.org/licenses/Apache-2.0)
[![Build and Test](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_behavior/actions/workflows/ci.yml/badge.svg)](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_behavior/actions/workflows/ci.yml)

![PolarBear Logo](https://raw.githubusercontent.com/SMBU-PolarBear-Robotics-Team/.github/main/.docs/image/polarbear_logo_text.png)

## RMUL 3V3 实车决策

本包负责双点巡航、残血回家和停车。导航由导航同学单独启动。以下命令在 `RMUC_2` 仓库根目录执行，使用 ROS 2 Humble 和默认命名空间。

[实车更新与编译](#实车更新与编译) · [启动决策](#启动决策) · [停车与恢复](#停车与恢复) · [上传和合并](#上传和合并) · [串口说明](../rm_serial_driver/README.md)

### 实车更新与编译

上传并合入 `master` 后再更新实车。先停车并退出旧决策和串口进程，检查工作区，保存车上已有的点位和标定改动。

```bash
git status --short --branch
```

确认工作区干净后更新。仅编译当前代码时跳过这一步。

```bash
git switch master && git pull --ff-only origin master
```

编译决策、串口及所需工作区依赖。

```bash
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 MAKEFLAGS=-j4 colcon build --symlink-install \
  --packages-up-to pb2025_sentry_behavior rm_serial_driver --parallel-workers 2
```

每个运行 ROS 命令的新终端都先加载环境。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

### 启动决策

**先换点位。** [默认配置](params/rmul_3v3_decision.yaml) 中的 `home_pose`、`patrol_point_1`、`patrol_point_2` 来自旧地图。按现场地图填写补给点、A 点和 B 点，每个点都是三个浮点数 `[x 米, y 米, yaw 弧度]`。也可以在启动命令末尾加 `params_file:=/绝对路径/场地.yaml` 指定车上的配置。

导航启动后，确认能看到 Nav2 动作服务端，且 TF 时间戳持续更新。查看 TF 后按 Ctrl+C 退出。

```bash
ros2 action info /navigate_to_pose
ros2 run tf2_ros tf2_echo map gimbal_yaw_fake
```

**下面两种启动方式只选一种。** 不要同时运行旧行为树。

串口尚未启动时，按实际设备名联合启动决策和串口。

```bash
ros2 launch pb2025_sentry_behavior rmul_3v3_decision_launch.py with_serial:=true device_name:=/dev/ttyACM0
```

若已按[串口包说明](../rm_serial_driver/README.md#单独启动串口)启动驱动，只启动决策。

```bash
ros2 launch pb2025_sentry_behavior rmul_3v3_decision_launch.py
```

### 停车与恢复

在另一个已加载环境的终端中，按需单独执行下列命令。

| 操作 | 命令 |
| --- | --- |
| 人工停车并锁定 | `ros2 service call /rmul_3v3/stop std_srvs/srv/Trigger '{}'` |
| 查看状态 | `ros2 topic echo /rmul_3v3/state --once` |
| 查看运动许可 | `ros2 topic echo /rmul_3v3/motion_enabled --once` |
| 排除故障后确认恢复 | `ros2 service call /rmul_3v3/resume std_srvs/srv/Trigger '{}'` |

运行中比赛状态或血量中断达 1 秒、定位失效或 TF 超时达 0.5 秒，都会进入 `FAULT_STOP`。数据恢复后仍保持停车。比赛进行中、血量大于 0、数据有效且导航已就绪并完成旧目标取消后，人工确认现场安全再调用恢复。检查返回值 `success` 和 `message`。停车锁只在当前决策进程内有效。

### 默认策略

| 条件 | 动作 |
| --- | --- |
| 比赛阶段为 4，血量、定位及导航有效 | 按血量选目标。正常从 A 点开始，A、B 交替，每次到点停 10 秒 |
| 血量 1–150 | 立即回家，途中恢复到 151–379 仍继续回家 |
| 回家途中或补给时血量 ≥380 | 恢复巡航 |
| 到家已满 20 秒且血量 ≥250 | 也可恢复巡航，低于 250 继续等 |
| 血量为 0 | 进入 `DEAD_WAIT`，停车等复活。复活后低于 380 先回家 |
| 单次导航达到 25 秒 | 巡航切下一个点，回家重试补给点 |

小陀螺关闭，决策不依赖自瞄。上车前与电控核对姿态码 1、3 和裁判数据刷新频率。

### 临时调参与离线联调

以下坐标仅展示格式。修改当前目标会取消旧目标并重新发点。重启后重新读取 YAML。

```bash
ros2 param set /rmul_3v3_decision home_pose '[-0.9, -6.0, 0.0]'
ros2 param set /rmul_3v3_decision patrol_point_1 '[5.7, -2.93, 0.0]'
ros2 param set /rmul_3v3_decision patrol_point_2 '[2.7, -0.53, 0.0]'
ros2 param set /rmul_3v3_decision patrol_dwell_sec 10.0
```

仅在与实车隔离的 ROS 域中使用下面的命令。需要模拟 Nav2 和 TF。`dry_run` 只禁用本次启动的串口，决策仍会发布导航目标和运动许可。`ignore_game_status` 跳过比赛阶段检查，首次收到血量后仍检查血量及其更新频率。

```bash
ros2 launch pb2025_sentry_behavior rmul_3v3_decision_launch.py with_serial:=true dry_run:=true ignore_game_status:=true
```

### 上传和合并

在开发机仓库根目录操作。先确认当前分支为 `decision`，检查两个包内的变更和已有暂存内容。

```bash
git status --short --branch
git add -- src/pb2025_sentry_behavior src/rm_serial_driver
git diff --cached --stat
git diff --cached --check
```

确认仅包含本次决策和串口改动及这两份 README，且检查通过后，提交并上传 `decision`。

```bash
test "$(git branch --show-current)" = decision &&
git commit -m "RMUL 3V3 双点巡航、残血回家和串口停车保护" &&
git push origin decision
```

将已上传的 `decision` 合入 `master` 并推送，最后回到 `decision`。

```bash
git fetch origin &&
git switch master &&
git merge --ff-only origin/master &&
git merge --ff-only origin/decision &&
git push origin master &&
git switch decision
```

如果无法快进，先检查分支差异并与队友协调。不要强推。合入完成后，按[实车更新与编译](#实车更新与编译)部署。

---

## 原行为树使用说明

以下保留原行为树的独立建仓、启动和插件参考。RMUL 3V3 使用上面的[启动决策](#启动决策)命令。原行为树没有运动许可心跳，单独使用时请查看[串口兼容说明](../rm_serial_driver/README.md#运动保护)。

## 1. Overview

> 开发中，不考虑向前兼容性，仅供参考，请谨慎使用。文档可能不会及时更新以反映代码的最新变化。

基于 [BehaviorTree.CPP](https://github.com/BehaviorTree/BehaviorTree.CPP) 和 [BehaviorTree.ROS2](https://github.com/BehaviorTree/BehaviorTree.ROS2) 的行为树框架与插件，用于 [RoboMaster](https://www.robomaster.com) 2025 赛季哨兵机器人。

## 2. Quick Start

### 2.1 Setup Environment

- Ubuntu 22.04
- ROS2 Humble
- BehaviorTree.CPP (Developed with release [4.6.2](https://github.com/BehaviorTree/BehaviorTree.CPP/releases/tag/4.6.2))

### 2.2 Create Workspace

```bash
mkdir -p ~/ros_ws
cd ~/ros_ws
```

```bash
pip install vcstool2
```

```bash
git clone https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_behavior.git src/pb2025_sentry_behavior
```

```bash
vcs import --recursive src < src/pb2025_sentry_behavior/dependencies.repos
```

### 2.3 Build

```bash
rosdepc install -r --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y
```

```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=release
```

### 2.4 Running

```bash
ros2 launch pb2025_sentry_behavior pb2025_sentry_behavior_launch.py
```

## 3. Behaviors

### 3.1 Action

#### CalculateAttackPose

![attack_behavior](https://raw.githubusercontent.com/LihanChen2004/picx-images-hosting/master/attack_behavior.99th7cowh5.gif)

`CalculateAttackPose` 动作节点用于计算并输出进攻坐标，该节点基于敌方坐标和全局代价地图生成候选点，过滤出可行点，并选择最佳攻击点。

Input Ports:

- `costmap_port`：类型为 `nav_msgs::msg::OccupancyGrid`，表示全局代价地图。
- `tracker_port`：类型为 `auto_aim_interfaces::msg::Target`，表示视觉估计得到的目标状态信息。Related repo: [armor_tracker](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_rm_vision/tree/main/armor_tracker)

Output Ports:

- `goal`：类型为 `geometry_msgs::msg::PoseStamped`，表示发送给导航系统的目标姿态。

Parameters:

- `attack_radius`：以目标位置为圆心的半径，default: 3.0。
- `num_sectors`：划分扇区数量，default: 36。
- `cost_threshold`：代价阈值，default: 50。
- `robot_base_frame`：机器人基坐标系，default: "chassis"。
- `transform_tolerance`：查询 tf 超时时间，default: 0.5。
- `visualize`：是否启用可视化，default: false。

##### 功能描述

1. **transformToCostmapFrame**：将敌方位置转换到代价地图框架。
2. **generateCandidatePoints**：生成候选攻击点。
3. **filterFeasiblePoints**：过滤出可行的攻击点。
4. **selectBestPoint**：选择最佳攻击点。
5. **createAttackPose**：创建攻击姿态。
6. **createVisualizationMarkers**：创建可视化标记。

#### PubTwist

以 `geometry_msgs/msg/Twist` 的形式发布速度，用于控制底盘运动。

#### SendNav2Goal

创建 Client，以 `nav2_msgs/action/NavigateToPose` 的形式发送 Navigation2 目标点。

> [!CAUTION]
> BehaviorTree.ROS2 中存在 bug，导致继承自 [RosActionNode](https://github.com/BehaviorTree/BehaviorTree.ROS2/blob/cc31ea7b97947f1aac6e8c37df6cec379c84a7d9/behaviortree_ros2/include/behaviortree_ros2/bt_action_node.hpp#L80) 的节点无法被正确 halt，最终导致行为树被 shutdown。因此，下面提供了一个以 topic 代替 action 发布 goal_pose 的临时方案 `PubNav2Goal`，坏处是无法实时获取到 action 的 feedback 和 result。
>
> Related Issue:  [#18 Error when canceling action during halt()](https://github.com/BehaviorTree/BehaviorTree.ROS2/issues/18)

#### PubNav2Goal

以 `geometry_msgs/msg/pose_stamped` 的形式发布 Navigation2 目标点。

### 3.2 Condition

#### IsAttacked

通过 GlobalBlackboard 获取实时的 `pb_rm_interfaces::msg::RobotStatus` 类型数据，判断机器人是否受到攻击，并根据裁判系统装甲模块反馈的信息输出敌方可能的角度位置。该条件节点会根据输入端口的配置，检查以下几个条件：

- `key_port`：从 GlobalBlackboard 获取 `RobotStatus` 消息
- `gimbal_pitch`：输出固定的云台俯仰角度（0.0）
- `gimbal_yaw`：输出敌方可能的角度位置

如果检测到装甲板被击中，则返回 `SUCCESS`，并输出相应的云台角度；否则返回 `FAILURE`。

#### IsDetectEnemy

通过视觉模块判断是否感知到敌方。

- `armor_id`：预期的装甲 ID 列表。可以是多个数字，用 `;` 分隔
- `max_distance`：敌方目标的最大距离

如果视觉模块感知到的敌方在 `armor_id` 列表中，且距离小于 `max_distance`，则返回 SUCCESS，否则返回 FAILURE。

#### IsGameStatus

通过 GlobalBlackboard 获取实时的 `pb_rm_interfaces::msg::GameStatus` 类型数据，判断当前比赛状态是否在输入的时间范围内且处于预期的比赛阶段。该条件节点会根据输入端口的配置，检查以下几个条件：

- `key_port`：从 GlobalBlackboard 获取 `GameStatus` 消息
- `expected_game_progress`：预期的比赛阶段
- `min_remain_time`：最小剩余时间（秒）
- `max_remain_time`：最大剩余时间（秒）

如果比赛阶段和剩余时间都符合预期，则返回 `SUCCESS`，否则返回 `FAILURE`。

#### IsRfidDetected

通过 GlobalBlackboard 获取实时的 `pb_rm_interfaces::msg::RfidStatus` 类型数据，判断机器人是否检测到指定的 RFID 标签。该条件节点会根据输入端口的配置，检查以下几个位置的 RFID 状态：

- `key_port`：从 GlobalBlackboard 获取 `RfidStatus` 消息
- `friendly_fortress_gain_point`：己方堡垒增益点
- `friendly_supply_zone_non_exchange`：己方与兑换区不重叠的补给区 / RMUL 补给区
- `friendly_supply_zone_exchange`：己方与兑换区重叠的补给区
- `center_gain_point`：中心增益点（仅 RMUL 适用）

如果任意一个配置为 `true` 的位置检测到 RFID 标签，则返回 `SUCCESS`，否则返回 `FAILURE`。

#### IsStatusOK

通过 GlobalBlackboard 获取实时的 `pb_rm_interfaces::msg::RobotStatus` 类型数据，判断机器人的状态是否正常。该条件节点会根据输入端口的配置，检查以下几个条件：

- `key_port`：从 GlobalBlackboard 获取 `RobotStatus` 消息
- `hp_min`：最低血量
- `heat_max`：最大发射机构的射击热量
- `ammo_min`：最小弹丸允许发弹量

如果机器人的 HP、热量和弹药量都在预期范围内，则返回 `SUCCESS`，否则返回 `FAILURE`。


robot_id: 7
robot_level: 0
current_hp: 400
maximum_hp: 0
shooter_barrel_cooling_value: 0
shooter_barrel_heat_limit: 0
shooter_17mm_1_barrel_heat: 0
robot_pos:
  position:
    x: 0.0
    y: 0.0
    z: 0.0
  orientation:
    x: 0.0
    y: 0.0
    z: 0.0
    w: 1.0
armor_id: 0
hp_deduction_reason: 0
projectile_allowance_17mm: 300
remaining_gold_coin: 0
is_hp_deduced: false
---
robot_id: 7
robot_level: 0
current_hp: 400
maximum_hp: 0
shooter_barrel_cooling_value: 0
shooter_barrel_heat_limit: 0
shooter_17mm_1_barrel_heat: 0
robot_pos:
  position:
    x: 0.0
    y: 0.0
    z: 0.0
  orientation:
    x: 0.0
    y: 0.0
    z: 0.0
    w: 1.0
armor_id: 0
hp_deduction_reason: 0
projectile_allowance_17mm: 300
remaining_gold_coin: 0
is_hp_deduced: false
---
