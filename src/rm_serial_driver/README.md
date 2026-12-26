# rm_serial_driver

ROS 2 Humble 裁判与底盘串口驱动。上位机接收 17 字节裁判帧，发送 16 字节速度和姿态帧。基于 [chenjunnn](https://github.com/chenjunnn) 的 [rm_serial_driver](https://gitlab.com/rm_vision/rm_serial_driver) 修改，使用 Boost.Asio 和 Boost.System。

[决策与串口联合启动](../pb2025_sentry_behavior/README.md#启动决策) · [人工停车与恢复](../pb2025_sentry_behavior/README.md#停车与恢复) · [上传和合并](../pb2025_sentry_behavior/README.md#上传和合并) · [实车更新](../pb2025_sentry_behavior/README.md#实车更新与编译)

## 编译与设备检查

在 `RMUC_2` 仓库根目录执行。已经按决策包说明联合编译过时可跳过编译。

```bash
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 MAKEFLAGS=-j4 colcon build --symlink-install --packages-up-to rm_serial_driver
```

每个新终端先加载环境。检查设备名、设备所属组和当前用户组。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ls -l /dev/ttyACM0
id -nG
```

## 单独启动串口

**同一个串口只启动一个驱动。** 决策已用 `with_serial:=true` 联合启动时，直接跳到[检查收发](#检查收发)。单独启动驱动后，决策使用默认的 `with_serial:=false`。

```bash
ros2 launch rm_serial_driver serial_driver.launch.py device_name:=/dev/ttyACM0 baud_rate:=115200
```

[串口配置](config/serial_driver.yaml)默认使用 115200、8N1、无流控。设备名按车上实际值修改。可在启动时加 `config_file:=/绝对路径/serial_driver.yaml` 指定配置，命令行参数优先。参数在启动时读取。

- 排查收包问题时，在启动命令末尾加 `debug_raw_hex:=true` 抽样打印接收字节。
- 离线检查发送逻辑时，单独使用下面的命令。驱动不打开设备，日志会显示待发速度，无法接收实车裁判数据。

```bash
ros2 launch rm_serial_driver serial_driver.launch.py dry_run:=true
```

## 检查收发

另开已加载环境的终端。以下使用默认命名空间，按需逐条执行。`--once` 等待一条消息，按 Ctrl+C 可退出等待。

| 检查项 | 命令 |
| --- | --- |
| 比赛阶段和剩余时间 | `ros2 topic echo /referee/game_status --once` |
| 血量、弹量和机器人 ID | `ros2 topic echo /referee/robot_status --once` |
| 补给区和堡垒 RFID | `ros2 topic echo /referee/rfid_status --once` |
| 基地血量和堡垒状态 | `ros2 topic echo /referee/event_data --once` |
| 决策运动许可 | `ros2 topic echo /rmul_3v3/motion_enabled --once` |
| 导航速度输入 | `ros2 topic echo /cmd_vel_base_real_yaw --once` |
| 姿态码输入 | `ros2 topic echo /sentry_status --once` |

启动日志应出现 `Opened`。观察 `RX` 日志核对比赛阶段和血量，观察 `TX` 日志核对经过保护后的速度。调用[人工停车](../pb2025_sentry_behavior/README.md#停车与恢复)后，运动许可应为 `false`，`TX` 的三个速度应为零。`/rm_serial_driver/received_robot_mode` 只回显本地姿态码，不能用来判断下位机是否收到发包。

## 运动保护

- 3V3 默认开启 `require_motion_enable`。驱动收到有效运动许可和新速度后才会发出非零速度。许可撤销、许可中断达 0.4 秒或速度中断达 0.25 秒时，三个速度分量归零。
- 重新放行的第一帧发零，之后等待新的速度输入。姿态码更新不会延长旧速度的有效期。串口断开后清空旧速度，约 1 秒后重试连接。
- 只有单独运行不发布运动许可的旧行为树时，才可在串口启动命令末尾加 `require_motion_enable:=false`。此时仍检查速度超时。3V3 联合启动始终检查许可。

## 电控协议

数据按小端排列，无填充，字段偏移见 [packet.hpp](include/rm_serial_driver/packet.hpp)。校验通过后才发布裁判话题。

| 上位机方向 | 字段顺序 |
| --- | --- |
| 收 17 字节 | `0x5A`、机器人 ID、比赛阶段、剩余时间、血量、弹量、基地血量、堡垒状态、两种补给 RFID、堡垒 RFID、CRC16 |
| 发 16 字节 | `0x5A`、三个 float32 速度（linear.x、linear.y、angular.z）、uint8 姿态码、CRC16 |

上车前和电控核对姿态码 1、3、裁判数据更新频率及下位机失联停车逻辑。17 字节帧无法区分缓存重发与内容相同的新数据。上位机断电或串口断开时无法发送停车帧，底盘需能独立停车。
