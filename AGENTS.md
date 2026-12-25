# AGENTS.md — RoboStack-RT (GPT / Codex 协作指令)

本文件为 GPT / OpenAI Codex 及所有 AI 编程助手的自动加载指令。开始任何编码、重构或测试任务前，请务必先遵守以下硬性约束。完整规范见 `docs/PROJECT_SPEC.md`。

## 1. 项目概况与环境
* **目标**：基于 `ros2_control` + Linux `SocketCAN`（CAN FD）+ 虚拟电机模拟器 + `rmw_zenoh` 的全栈实时控制仿真平台（纯软件仿真，无物理硬件）。
* **环境**：Ubuntu 24.04 LTS | ROS 2 Jazzy | GCC 13+ (C++17) | Colcon
* **当前阶段**：Phase 10（目标 v2.3.0，当前发布 v2.2.0）。VM 守卫、缺页与 write 探针复测已通过，物理机对照待验证。托管 CI 结果见 GitHub Actions。

## 2. 常用构建与测试命令
```bash
# 初始化虚拟 CAN FD 接口 (vcan0, MTU=72)
sudo ./scripts/setup_vcan.sh

# 编译全部包（开启严格告警）
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release

# 运行单元测试
colcon test --event-handlers console_direct+
colcon test-result --verbose

# Phase 10 · 完整隔离构建与复测见 docs/phase10/README.md
colcon build --base-paths src --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_CLANG_TIDY=clang-tidy
source install/setup.bash
./scripts/audit_rt_env.sh
ros2 run robostack_benchmark run_jitter_benchmark.py --samples 5000 --rt-guard --assert-rt-clean --out-dir "$(mktemp -d)"
sudo -v
python3 tools/robotrace/experiments/run_robotrace_ebpf.py --probe write --samples 5000 --threshold-us 200

# Phase 9 专项复测，使用普通用户，要求 wbcan 未加载。完整回归见 docs/adr/003-wbcan-kernel-fault-injection.md
./scripts/verify_phase9.sh
source install/setup.bash
build/mj-env/bin/python tools/blackbox/run_blackbox_demo.py

# Phase 8 黑匣子（按 tools/blackbox/README.md 准备环境，确保 vcan0 空闲）
colcon test --packages-select robostack_protocol robostack_hw_can robostack_blackbox --return-code-on-test-failure
source install/setup.bash
build/mj-env/bin/python tools/blackbox/run_blackbox_demo.py

# Phase 7 单独验证（按 tools/mujoco_sim/README.md 安装，确保 vcan0 空闲）
source install/setup.bash
MUJOCO_TEST_VCAN=vcan0 build/mj-env/bin/python -m pytest -q tools/mujoco_sim/test_can_protocol.py
build/mj-env/bin/python tools/mujoco_sim/run_demo.py --viewer

# RoboTrace 冒烟验证（先按 tools/robotrace/README.md 检查环境）
source install/setup.bash
python3 tools/robotrace/experiments/run_robotrace_ab.py --samples 2500 --rounds AB
python3 tools/robotrace/experiments/run_robotrace_ebpf.py --samples 5000 --probe sched

# 代码格式检查
find src -name '*.hpp' -o -name '*.cpp' | xargs clang-format --dry-run --Werror

# 切换中间件运行
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
```

## 3. 不可逾越的红线约束（Hard Rules）
1. **严格范围控制**：
   * 严禁引入 Gazebo / Isaac Sim。
   * 严禁实现完整 CiA 301/402 CANopen 协议栈（仅使用 `robostack_protocol` 中的轻量级 PDO/Heartbeat/EMCY 帧）。
   * `robostack_protocol`、`robostack_motor_sim` 和 `robostack_rt_guard` **严禁依赖 `rclcpp` 或任何 ROS 2 头文件**。
2. **实时安全红线（RT-Safety）**：
   * 在 `HardwareInterface::read()` 和 `write()` 热路径中，**绝对禁止**动态内存分配（`new`/`malloc`/`std::string` 拼接/未预分配的 `vector::push_back`）、**绝对禁止**阻塞 I/O 或 `std::cout`/`RCLCPP_INFO` 高频打印、**绝对禁止**抛出异常。
   * SocketCAN 必须使用非阻塞模式（`O_NONBLOCK`）+ 自定义 RAII 文件描述符封装。
3. **代码质量**：
   * C++17，开启 `-Wall -Wextra -Wpedantic -Werror`。
   * 遵循 `.clang-format` 风格；私有成员变量加尾缀下划线（如 `socket_fd_`）。
   * 不允许修改无关文件，严禁将 `build/`、`install/`、`log/` 纳入 Git。

## 4. GPT 输出与交接要求
* 修改代码前，先简述改动方案及涉及的文件路径。
* 每次新增核心逻辑（尤其是协议编解码、状态机、看门狗），必须同步提供对应的 GoogleTest 单元测试。
* 输出完毕后，给出明确的本地验证命令供开发者运行核对。
