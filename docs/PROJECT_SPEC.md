# RoboStack-RT 工程规范与任务书（GPT 辅助协作版）

> **文档用途**：本规范作为人类开发者与 GPT（ChatGPT / Codex 等）协作开发时的**唯一事实来源（Single Source of Truth）**。在每次开启新对话或分配开发任务时，请将本文件或 `AGENTS.md` 提供给 GPT，要求其严格遵守本文件定义的架构边界、实时性红线、目录结构与交付标准。

* **项目名称**：`RoboStack-RT`（基于 `ros2_control`、CAN FD 与新一代中间件的机器人全栈实时控制仿真平台）
* **当前版本**：v2.2.0（Phase 1～9 已发布，Phase 10 目标 v2.3.0，虚拟机复测完成）
* **目标环境**：Ubuntu 24.04 LTS（原生 Linux 优先）+ ROS 2 Jazzy + GCC 13+（C++17/20）
* **硬件约束**：纯软件仿真（无物理外部硬件），基于 Linux `vcan` 或自定义虚拟 CAN 内核驱动 `wbcan`（支持 `debugfs` 故障注入）

---

## 一、 项目任务书（Project Charter & Roadmap）

### 1.1 核心目标与范围边界
* **In-Scope（必须实现）**：
  1. 基于 `ros2_control` 的自定义 C++ `SystemInterface` 插件，通过 `SocketCAN`（CAN FD 模式）与虚拟电机通信。
  2. 独立 C++ 进程实现的虚拟电机/底盘物理模拟器（2 轮差速底盘），周期性回传编码器状态。
  3. 借鉴 CANopen 思想的轻量级 CAN FD 协议（PDO 控制/反馈、心跳、急停状态字）。
  4. 通信断链看门狗、故障注入下的 E-Stop 安全停机与自动恢复状态机。
  5. Linux 实时化改造（`mlockall`、`SCHED_FIFO`、CPU 绑核）与 `stress-ng` 干扰下的抖动压测。
  6. `FastDDS`（默认）与 `rmw_zenoh` 的同条件端到端延迟、CPU 与内存基准对比。
  7. 无锁 SPSC 发送遥测、同轮 TX/RX 间隔对齐及按需 eBPF 内核观测。
  8. 可选 MuJoCo 后端通过原生 SocketCAN 复用现有帧协议，独立支持物理步进、故障握手和录制。
  9. 黑匣子独立旁路采集与故障回放。响应耗时仅比较同源 CAN 内核时间戳，跨源展示使用各自触发锚点。
  10. 可选 `wbcan` 内核故障注入、发送背压回归及握手成功后的双轮恢复斜坡。
  11. 可选的实时路径运行时门禁、同线程缺页与切换计数、内核写延迟和环境审计。
* **Out-of-Scope（严禁 GPT 过度设计）**：
  * 不实现完整的 CiA 301/402 CANopen 协议栈（不写对象字典、EDS 解析器）。
  * 不引入 Gazebo / Isaac Sim。默认使用轻量级 C++ 模拟器，独立的 MuJoCo 工具不引入核心包依赖。
  * 不修改 ROS 2 或 `ros2_control` 上游源码。

### 1.2 分阶段任务拆解与验收标准（DoD）

| 阶段 | 核心任务（GPT 辅助执行单元） | 交付物 | 强制验收标准（Definition of Done） |
| :--- | :--- | :--- | :--- |
| **Phase 1**<br>基座与协议（已完成） | 1. 初始化工作空间与 CI 配置<br>2. 定义 `robostack_protocol`（CAN FD 帧结构体与编解码单元测试）<br>3. 编写 `vcan` 开启 CAN FD（MTU=72）初始化脚本 | `robostack_protocol` 包、`scripts/setup_vcan.sh`、单元测试 | `colcon test` 100% 通过；`candump vcan0` 能抓到合法 CAN FD 帧。 |
| **Phase 2**<br>控制闭环（功能与帧连续性验收已完成） | 1. 实现 `robostack_motor_sim`（独立 C++ 物理模拟器）<br>2. 实现 `robostack_hw_can`（`ros2_control` 插件）<br>3. 编写 URDF、控制器 YAML 与 Launch 文件 | `robostack_motor_sim`、`robostack_hw_can`、`robostack_bringup` | 500Hz 控制循环连续运行 10 分钟无丢帧、无内存增长（RSS 稳定）；RViz2 模型响应速度指令平滑运动。 |
| **Phase 3**<br>故障与自愈（已完成，实测 20/20） | 1. 实现反馈看门狗、序号停滞、连续 CRC、远端心跳和链路断开检测<br>2. 实现 `ACTIVE -> FAULT -> RECOVERING -> ACTIVE`<br>3. 在 `vcan0` 上编写用户态故障注入回归脚本 | 状态机更新、`scripts/run_fault_regression.py`、故障测试报告 | `SIGSTOP`/`SIGCONT` 模拟丢帧，Python 注入错 CRC 帧，`ip link set vcan0 down/up` 模拟链路断开。故障发生后 100ms 内触发急停，故障清除后 1s 内恢复，连续 20 轮通过率 100%。`wbcan` 为可选扩展。 |
| **Phase 4**<br>实时与压测（已完成） | 1. 引入 `mlockall`、`SCHED_FIFO` 与 CPU 绑核配置<br>2. 编写 `stress-ng` 干扰下的抖动采样与 CDF 绘图脚本<br>3. 完成 `FastDDS` vs `rmw_zenoh` 同条件自动化 A/B 压测 | `robostack_benchmark`、[Phase 4 压测报告](benchmark_report.md)、`docs/benchmarks/` 原始数据与图表 | Baseline 与 RT-Tuned 各 100,000 个周期。FastDDS 与 Zenoh 各三档载荷，共 30,000 条样本，序号无缺口。报告包含抖动、端到端延迟、CPU 与 RSS。 |
| **Phase 5**<br>无锁遥测（已完成） | SPSC 与异步落盘、发送分段、序号对齐 | TxTraceLogger 与 A/B 分析工具 | 6 轮交叉实验，核对丢弃、序号与发送结果，报告轮间波动 |
| **Phase 6**<br>内核归因（已完成） | 识别 FIFO 线程、关联调度事件、量化追踪开销 | RoboTrace 与[综合报告](robotrace/reports/phase5_6_diagnosis.md) | 100,000 周期 sched 采集及无追踪对照，保留未解释窗口，空直方图不得用于推断 |
| **Phase 7**<br>物理仿真（已完成） | Python CAN FD 编解码、MuJoCo 2 ms 步进与录屏 | [模型与运行指南](../tools/mujoco_sim/README.md)、[演示](mujoco_demo.gif) | 协议与硬件包相对 v1.1.0 零差异，黄金向量和故障测试通过，实测急停、Disable 握手与恢复 |
| **Phase 8**<br>机器人黑匣子（已完成） | 旁路缓存、EMCY 触发、异步写盘、诊断与回放 | `robostack_blackbox` 与[离线工具](../tools/blackbox/README.md) | 协议与硬件包相对 v2.0.0 零差异，覆盖前 10 s、后 5 s，验证 MCAP、三路零容量淘汰、20 s 冷却和回放 |
| **Phase 9**<br>内核注入与恢复斜坡（已完成） | debugfs 故障注入、恢复指令限幅及闭环回归 | [ADR 003](adr/003-wbcan-kernel-fault-injection.md)、[验收数据](phase9/README.md) | 驱动专项 6/6、5 类故障各 4 轮全部通过，确认 Disable 握手。黑匣子复测最大指令步幅 0.040 rad/s，窗口内无序号缺口。 |
| **Phase 10**<br>实时路径门禁（虚拟机已验证） | LD_PRELOAD 守卫、线程缺页、CI 与 write 复测 | [ADR 004](adr/004-rt-guard-enforcement.md)、[实测记录](phase10/README.md) | 正向 10,000 周期零违规，反向命中堆操作。模拟器主次缺页为零、控制线程主缺页为零。write 直方图非空。物理机对照待验证。托管 CI 结果见 GitHub Actions。 |

Phase 2 的 10 分钟无界面实测中，RPDO 与 TPDO 序号均连续，未发现 CRC 错误或 EMCY。模拟器 RSS 保持 3,700 KiB，Controller Manager RSS 为 54,432–54,440 KiB。Controller Manager 配置为 500 Hz，RPDO 实测 499.316 Hz，记录 220 条周期超期告警。零超期的实时调度指标继续在后续实时化工作中验证。

Phase 3 在 vcan0 上完成了丢帧、坏 CRC 和链路断开三类故障的 20 轮回归，全部通过。Phase 4 在 stress-ng 干扰下完成 Baseline 与 RT-Tuned 各 100,000 个周期，P99 / P99.9 抖动分别下降 89.67% / 84.55%。FastDDS 与 Zenoh 各测三档载荷，64 B 的 P99 分别为 273.814 / 432.422 µs。完整延迟、CPU 和 RSS 口径见[压测报告](benchmark_report.md)。

---

## 二、 项目目录标准（符合 GPT / Codex 协作规范）

仓库根目录包含 **`AGENTS.md`**（OpenAI Codex / GPT 通用指令入口），并保持高度模块化的 ROS 2 Colcon 结构，避免单文件过大导致上下文截断。

```text
robostack-rt/
├── AGENTS.md                        # [核心] GPT / Codex 行为准则、编译命令、红线约束与当前进度
├── README.md                        # 项目总览、架构图、快速启动与压测结论
├── LICENSE                          # Apache-2.0
├── .clang-format                    # C++ 统一格式化配置（ROS 2 / Google 风格）
├── .clang-tidy                      # C++ 静态分析配置
├── .gitignore
├── .github/
│   └── workflows/
│       └── ci.yml                   # GitHub Actions：构建、单测、格式检查
├── docs/
│   ├── PROJECT_SPEC.md              # 本任务书全文
│   ├── protocol_spec.md             # CAN FD 帧字节级协议定义
│   ├── benchmark_report.md          # 实时性与中间件压测报告
│   └── adr/                         # 架构决策记录（Architecture Decision Records）
│       ├── 001-canfd-protocol.md
│       └── 002-rt-tuning-strategy.md
├── kernel/wbcan/                    # 可选的 Kbuild 模块，独立于 ROS 2
├── tools/wbcan/                     # 专项 pytest
├── scripts/
│   ├── verify_phase9.sh             # 模块专项测试与日志归档
│   ├── setup_vcan.sh                # 一键创建并配置 vcan0 (CAN FD, MTU=72)
│   ├── run_fault_regression.py      # 自动化故障注入与自愈回归测试
│   └── plot_benchmarks.py           # 压测数据可视化（生成 PNG/SVG 图表）
└── src/
    ├── robostack_rt_guard/         # 可选运行时检查与缺页探针，无 ROS 依赖
    ├── robostack_protocol/          # 纯 C++ 库（无 ROS 依赖）：CAN FD 结构体、编解码、CRC
    │   ├── include/robostack_protocol/
    │   ├── test/                    # GoogleTest 单元测试
    │   └── CMakeLists.txt
    ├── robostack_hw_can/            # ros2_control SystemInterface C++ 插件
    │   ├── include/robostack_hw_can/
    │   ├── src/
    │   ├── test/
    │   ├── robostack_hw_can.xml     # pluginlib 插件导出声明
    │   ├── CMakeLists.txt
    │   └── package.xml
    ├── robostack_motor_sim/         # 独立 C++ 虚拟电机/底盘物理模拟器（无 ROS 依赖）
    │   ├── include/robostack_motor_sim/
    │   ├── src/
    │   └── CMakeLists.txt
    ├── robostack_bringup/           # URDF/Xacro、控制器 YAML、Launch 文件、RViz 配置
    │   ├── config/
    │   ├── description/
    │   ├── launch/
    │   └── rviz/
    └── robostack_benchmark/         # 实时抖动探针与 FastDDS/Zenoh 延迟压测节点
        ├── src/
        └── scripts/
```

---

## 三、 架构标准（Architecture Standards）

### 3.1 分层解耦原则
* **纯 C++ 底层与 ROS 2 强隔离**：`robostack_protocol`、`robostack_motor_sim` 和 `robostack_rt_guard` **严禁引入 `rclcpp` 依赖**，保证协议与物理模拟器可独立编译、独立单测。
* **中间件透明性**：业务代码严禁硬编码任何特定 RMW（FastDDS/Zenoh）的专有 API，完全通过 `RMW_IMPLEMENTATION` 环境变量切换。

### 3.2 CAN FD 通信协议标准（`robostack_protocol`）
所有多字节字段统一采用 **小端序（Little-Endian）**，结构体使用 `static_assert(sizeof(...) <= 64)` 强校验，禁止直接依赖编译器未对齐填充。

| CAN ID | 名称 | 方向 | 频率 | 载荷定义（Bytes） |
| :--- | :--- | :--- | :--- | :--- |
| `0x101` | **RPDO_CMD**（控制指令） | HW -> Sim | 500 Hz | `[0..3] seq (uint32)` `[4..7] left_vel_cmd (float)` `[8..11] right_vel_cmd (float)` `[12] ctrl_word (uint8: 0=Disable, 1=Enable, 2=E-Stop)` `[13..15] reserved` `[16..19] crc32` |
| `0x201` | **TPDO_FB**（状态反馈） | Sim -> HW | 500 Hz | `[0..3] seq (uint32)` `[4..7] left_pos (float)` `[8..11] right_pos (float)` `[12..15] left_vel (float)` `[16..19] right_vel (float)` `[20] status_word (uint8)` `[21..23] reserved` `[24..27] crc32` |
| `0x701` | **HEARTBEAT**（心跳） | 双向 | 20 Hz | `[0] node_state (uint8)` `[1..4] uptime_ms (uint32)` |
| `0x081` | **EMCY**（紧急故障） | Sim -> HW | 事件触发 | `[0..1] error_code (uint16)` `[2] error_reg (uint8)` |

### 3.3 实时线程与故障状态机标准
* **实时循环模型**：
  * `controller_manager` 主线程运行于 500Hz（周期 2ms）。
  * 启动阶段调用 `mlockall(MCL_CURRENT | MCL_FUTURE)`；通过 `pthread_setschedparam` 设置 `SCHED_FIFO`（优先级 80）并绑定至独立性能核（P-Core）。
  * SocketCAN 必须配置为 **非阻塞模式（`O_NONBLOCK`）**，在 `read()` 中排空接收缓冲区并仅保留最新有效帧（Latest-Only 语义）。
* **故障状态机**：
  * `ACTIVE` 在有效反馈超过 50ms、远端心跳超过 200ms、连续 3 次反馈 CRC 错误、观测到同一序列号后又连续收到 5 帧相同序列号、有效非零 EMCY、反馈故障态或链路断开时进入 `FAULT`。合法反馈清零 CRC 计数，序列号变化清零停滞计数。
  * `FAULT` 持续发送零速 `EStop`。连续 10 帧合法且序号前进的反馈后切入 `RECOVERING`，允许反馈仍携带 `kFault`。重复或倒退的序列号、坏反馈、EMCY、链路断开或反馈超时会打断累计。
  * `RECOVERING` 发送零速 `Disable` 清除电机侧故障锁存。发送成功后收到序号前进的 `kReady` 或 `kRunning` 反馈才返回 `ACTIVE`。反馈或心跳超时、CRC 或序号达到阈值、EMCY 及链路断开都会使恢复重新进入 `FAULT`。
  * 仅在 `RECOVERING -> ACTIVE` 后按 `recovery_ramp_rate_rad_s2` 从零限制双轮指令。核心默认 0，Xacro 默认 20 rad/s²。单步时间上限 50 ms，双轮误差均不超过 0.0001 rad/s 时退出斜坡。故障或去激活立即取消斜坡。
  * SocketCAN 遇到 `ENETDOWN`、`ENETUNREACH` 或 `ENODEV` 时，`read()` / `write()` 通知状态机并向 Controller Manager 返回 `OK`。对同一 `ifindex` 执行 down/up 后沿用原文件描述符，热路径不重建 Socket。不可恢复的传输错误返回 `ERROR`。

---

## 四、 代码标准（Coding Standards — GPT 强约束）

### 4.1 C++ 实时安全红线（RT-Safety Rules）
在 `HardwareInterface::read()` 和 `HardwareInterface::write()` 及其调用的所有子函数中，**严禁出现以下操作**：
1. **严禁动态内存分配**：禁止 `new`、`delete`、`malloc`、`free`、`std::string` 拼接、`std::vector::push_back`（除非已提前 `reserve` 且有容量断言）。
2. **严禁阻塞 I/O 与标准输出**：禁止 `std::cout`、`printf`、高频 `RCLCPP_INFO`（日志必须使用 `RCLCPP_WARN_THROTTLE` 或无锁环形缓冲异步输出）。
3. **严禁无界锁与异常处理**：禁止在热路径中 `throw` 异常；跨线程共享状态优先使用 `std::atomic`（显式指定 `memory_order_acquire` / `release`）。

### 4.2 现代 C++ 工程规范
* **语言标准**：C++17（强制开启 `-Wall -Wextra -Wpedantic -Werror`）。
* **资源管理**：所有 Linux 文件描述符（如 SocketCAN `fd`）必须使用自定义 RAII 类封装，禁用拷贝构造/赋值，支持移动语义，析构时确保 `close(fd)`。
* **命名规范**：
  * 类名/结构体：`PascalCase`（如 `SocketCanDriver`）
  * 函数/变量：`snake_case`（如 `read_can_frame()`）
  * 类私有成员变量：尾缀下划线（如 `socket_fd_`）
  * 常量/枚举值：`kPascalCase` 或 `UPPER_SNAKE_CASE`
* **格式化**：提交前必须通过 `.clang-format` 格式化检查，无 `clang-tidy` 严重告警。

### 4.3 Python 规范（仅限测试与绘图脚本）
* 遵循 PEP 8，所有函数必须包含 **Type Hints**（类型注解）。
* 压测脚本必须将原始数据落盘为 `.csv`（含时间戳、周期差、RMW 类型），绘图脚本仅读取 `.csv` 生成图表，确保结果可复现。

---

## 五、 文档标准与上传协作标准

### 5.1 文档标准
1. **`AGENTS.md` 动态维护**：每完成一个 Phase 或新增关键构建参数，必须同步更新根目录 `AGENTS.md` 中的“当前状态”与“常用构建/测试命令”。
2. **ADR（架构决策记录）**：凡涉及重要技术选型，必须在 `docs/adr/` 下记录 1 页以内的短文档（背景 -> 备选方案 -> 最终决策 -> 后果）。
3. **代码注释**：`.hpp` 中 `public` 接口使用 Doxygen 注释；`.cpp` 仅解释 Why（内存序、超时阈值、硬件坑点）。

### 5.2 Git & CI/CD 标准
* **分支模型**：`main` 受保护；开发分支使用 `feat/<module>-<desc>`、`fix/<module>-<desc>`、`perf/<desc>`、`docs/<desc>`。
* **Commit Message**：遵循 Conventional Commits（`<type>(<scope>): <subject>`）。
* **CI 流水线**：每次 Push/PR 自动执行 `clang-format` 检查、`colcon build`（Release）、`colcon test` 与静态分析。
* **GPT 协作核对清单**：每次 GPT 输出代码后，人类开发者需确认其满足：无 RT 热路径堆分配/阻塞调用、编译 0 Warning/0 Error、单测通过、已格式化。
