# RoboStack-RT

RoboStack-RT 是面向 Ubuntu 24.04 和 ROS 2 Jazzy 的纯软件差速底盘实时控制仿真项目。开发环境使用 GCC 13+、C++17、Colcon、GoogleTest 和 clang-format。

## 当前进度

- **Phase 1 已完成**。CAN FD 协议包、虚拟 CAN 脚本、单测和 CI 已验收。
- **Phase 2 闭环联调已完成**。ROS 2 控制器以 500 Hz 配置运行，RViz2 接入模型和 TF。10 分钟长测中 RPDO 和 TPDO 序号连续；Controller Manager 有调度超期，实际 RPDO 为 499.316 Hz。
- **Phase 3 进行中**。当前实现故障检测和自愈状态机，主线回归使用 `vcan0` 与用户态故障注入。

## 软件包

| 包 | 职责 |
| --- | --- |
| `robostack_protocol` | 定义 CAN FD 报文，提供 C++17 编解码和 CRC 单测 |
| `robostack_motor_sim` | 通过 SocketCAN 模拟左右电机和编码器反馈 |
| `robostack_hw_can` | 连接 ros2_control 和虚拟 CAN，检测故障并恢复 |
| `robostack_bringup` | 安装双轮 URDF、差速控制器参数、Launch 与 RViz2 配置 |

## 快速启动

在 Ubuntu 工作区根目录执行：

```bash
source /opt/ros/jazzy/setup.bash
sudo ./scripts/setup_vcan.sh
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch robostack_bringup bringup.launch.py
```

在另一终端发布带时间戳的速度指令：

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic pub --rate 20 /diff_drive_controller/cmd_vel \
  geometry_msgs/msg/TwistStamped \
  '{header: auto, twist: {linear: {x: 0.25}, angular: {z: 0.0}}}'
```

## 故障与自愈

驱动从 `ACTIVE` 进入 `FAULT` 后持续发送零速 `EStop`。连续收到 10 帧合法且序号前进的反馈后，进入 `RECOVERING` 并发送零速 `Disable`。Socket 接受 `Disable` 后，序号前进的 `Ready` 或 `Running` 反馈使驱动恢复 `ACTIVE`。网卡 down/up 期间保留硬件插件和原 SocketCAN 文件描述符。

回归方案在 `vcan0` 上用 `SIGSTOP` / `SIGCONT` 模拟丢帧、Python 注入错 CRC 帧模拟位翻转，并用 `ip link set vcan0 down/up` 模拟链路断开。长期验收指标见[工程任务书](docs/PROJECT_SPEC.md)，协作约束见[AGENTS.md](AGENTS.md)。

## 驱动单测

```bash
colcon test --packages-select robostack_hw_can --event-handlers console_direct+
colcon test-result --test-result-base build/robostack_hw_can --verbose
```
