# RoboStack-RT

RoboStack-RT 是一个面向 Ubuntu 24.04 和 ROS 2 Jazzy 的纯软件机器人实时控制仿真工作空间。项目计划通过 `ros2_control` 和 Linux SocketCAN（CAN FD）连接双轮差速底盘模拟器，验证控制闭环、故障恢复和实时性能。

当前处于 **Phase 1（初始化与协议层）**。开发环境使用 GCC 13+、C++17、Colcon、GoogleTest 和 clang-format。

## 工作空间

- [`AGENTS.md`](AGENTS.md) 记录开发约束、实时读写路径要求和验证命令。
- [`docs/PROJECT_SPEC.md`](docs/PROJECT_SPEC.md) 定义协议帧、架构和各阶段验收标准。
- `src/robostack_protocol/` 用于协议实现与 GoogleTest 测试。
- `scripts/` 用于虚拟 CAN 初始化及后续测试工具，`.github/workflows/` 用于 CI。

## 构建与测试

协议包加入工作空间后，从仓库根目录运行以下命令。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --event-handlers console_direct+
colcon test-result --verbose
```
