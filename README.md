# RoboStack-RT

**在一台 Linux 主机上运行 500 Hz 差速底盘闭环，测量故障发生后多久急停、怎样恢复，以及控制周期在哪里变长。**

RoboStack-RT 用 `ros2_control` 驱动虚拟双轮底盘。指令和反馈经过 Linux SocketCAN，默认使用 `vcan0` 和独立 C++ 电机模拟器，无需物理 CAN 卡或电机。需要观察车体运动时，可切换到 MuJoCo。

[快速启动](#快速启动) · [系统架构](#系统架构) · [故障注入与回放](#故障注入与回放) · [实时路径检查](#实时路径检查) · [性能与延迟分析](#性能与延迟分析) · [开发与验证](#开发与验证)

![MuJoCo 演示：小车前进、转向、故障制动、握手恢复并停车](docs/mujoco_demo.gif)

**稳定版 [v2.2.0](https://github.com/gulu-123/RoboStack-RT/tree/v2.2.0)** 已包含 `wbcan` 和恢复斜坡。当前分支面向 **v2.3.0**，新增 RT-Guard、线程缺页统计和写调用延迟检查。[Phase 10 验收记录](docs/phase10/README.md)

## 快速启动

以下命令在仓库根目录运行。使用 Ubuntu 24.04、ROS 2 Jazzy、GCC 13+、Colcon 和已初始化的 rosdep。建议先用无界面模式验证通信。

### 1. 构建并启动闭环

```bash
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
sudo apt install iproute2 can-utils ros-jazzy-ros2controlcli
colcon build --base-paths src --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
sudo ./scripts/setup_vcan.sh
ros2 launch robostack_bringup bringup.launch.py use_rviz:=false
```

初始化脚本创建并启动 MTU 为 72 的 `vcan0`。看到 `diff_drive_controller` 激活后，保持这个终端运行。图形桌面环境可省略 `use_rviz:=false` 打开 RViz2。

### 2. 发送速度指令

在第二个终端进入仓库根目录。检查两个控制器都处于 `active`，随后以 20 Hz 下发带时间戳的线速度和角速度。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic pub --rate 20 /diff_drive_controller/cmd_vel \
  geometry_msgs/msg/TwistStamped \
  '{header: auto, twist: {linear: {x: 0.18}, angular: {z: 0.4}}}'
```

在第三个终端运行 `candump -n 12 vcan0`，检查 `101` 指令帧和 `201` 反馈帧。先停止速度发布器，观察控制器超时制动，再停止 Launch。

> 自动化实验会自行启动控制器和模拟器。开始前先停止手动闭环、速度发布器和其他压测进程。同一条总线上只运行一个电机后端。

## 系统架构

```mermaid
flowchart LR
    CMD["TwistStamped"] --> D["diff_drive_controller"]
    D --> CM["controller_manager<br/>500 Hz"]
    CM <--> HW["CAN 硬件插件<br/>看门狗与恢复斜坡"]
    HW <-->|RPDO / TPDO| BUS["SocketCAN FD<br/>vcan0 或 wbcan0"]
    BUS <-->|默认| SIM["C++ 电机模拟器"]
    BUS <-->|可选| MJ["MuJoCo · 2 ms"]
    DBG["debugfs"] -.->|仅 wbcan0| BUS
    BUS -.-> BB["故障黑匣子"]
    ROS["ROS 2 话题与系统指标"] -.-> BB
    BB --> OUT["MCAP · CSV · HTML · 回放"]
    BUS -.-> J["周期抖动探针"]
    G["RT-Guard"] -.-> HW
    G -.-> SIM
```

| 模块 | 作用 |
| --- | --- |
| [robostack_protocol](src/robostack_protocol) | C++17 编解码、显式小端序和 CRC32。定义控制、反馈、心跳和紧急故障帧。 |
| [robostack_hw_can](src/robostack_hw_can) | `SystemInterface` 插件，处理非阻塞收发、故障锁存、Disable 握手和双轮恢复斜坡。 |
| [robostack_motor_sim](src/robostack_motor_sim) | 独立 C++ 进程，模拟轮速惯性、编码器反馈和电机侧看门狗。 |
| [robostack_bringup](src/robostack_bringup) | 组合 URDF、控制器、模拟器、实时调度参数与 RViz2。 |
| [robostack_benchmark](src/robostack_benchmark) | 测量 CAN 帧间隔、调度状态、缺页和两套 RMW 的端到端延迟。 |
| [robostack_blackbox](src/robostack_blackbox) | 旁路采集 CAN、ROS 2 和系统指标，收到 EMCY 后异步保存故障窗口。 |
| [robostack_rt_guard](src/robostack_rt_guard) | 无 ROS 依赖的 CMake 包，提供可选预加载库、线程作用域和资源计数探针。 |

协议库、C++ 模拟器和守卫均不引入 ROS 2 头文件。可选内核模块 [wbcan](kernel/wbcan) 由 Kbuild 独立编译。[帧布局](docs/protocol_spec.md) · [协议设计](docs/adr/001-canfd-protocol.md)

## 故障注入与回放

控制器检测到反馈超时、连续 CRC 错误、序号停滞、心跳超时、远端故障或断链后进入 `FAULT`，持续请求零速急停。收到连续有效反馈后进入 `RECOVERING`，发送零速 Disable，确认电机解除故障后返回 `ACTIVE`。恢复限幅仅在握手成功后启动。

### 选择实验

| 目标 | 接口与准备 | 结果 |
| --- | --- | --- |
| 复跑丢帧、错帧和断链 | 默认 `vcan0`，运行下方脚本 | [20 轮用户态回归](docs/fault_regression_report.md) |
| 精确丢弃或篡改指定 ID 的帧、注入延迟和背压 | 空闲测试虚拟机，安装当前内核头文件，按 [ADR 003](docs/adr/003-wbcan-kernel-fault-injection.md) 加载 `wbcan0` | [驱动专项与 5 类故障回归](docs/phase9/report.md) |
| 查看物理运动或录屏 | 按 [MuJoCo 安装指南](tools/mujoco_sim/README.md) 准备 Python 环境 | 交互窗口或 MP4 |
| 重建一次急停与恢复 | 按 [黑匣子指南](tools/blackbox/README.md) 准备 MuJoCo、MCAP 和实时权限 | 故障报告、原始帧、ROS 消息和离线回放 |

```bash
sudo -v
out=$(mktemp -d)
./scripts/run_fault_regression.py --interface vcan0 --rounds 20 \
  --csv-out "$out/results.csv" --report-out "$out/report.md"
cat "$out/report.md"
```

`--backend auto` 根据接口类型选择注入方式。仅验证内核模块时，可在未加载 `wbcan` 的虚拟机上运行 `./scripts/verify_phase9.sh`，脚本完成 6 项专项测试后卸载模块。

### 从急停到平滑恢复

```bash
# 以下演示分别运行，使用空闲的 vcan0
build/mj-env/bin/python tools/mujoco_sim/run_demo.py --viewer
build/mj-env/bin/python tools/blackbox/run_blackbox_demo.py
```

黑匣子保留故障前 10 秒和后 5 秒。打开 `blackbox_records/demo_*/fault_001/report.html` 查看同源 CAN 时间戳计算的响应时间，播放 `replay.mp4` 查看编码器轨迹。原始数据保存在同目录的 MCAP、CSV 和 JSON 文件中。

Phase 8 的黑匣子记录暴露了恢复时的轮速指令阶跃。Phase 9 在 Xacro 中将 `recovery_ramp_rate_rad_s2` 设为 20.0。两轮实验均以 3.6 rad/s 为目标，统计从首次 Disable 到重新 Enable 后 200 ms 的指令。

| [恢复窗口实测](docs/phase9/README.md) | 原始闭环 | 启用斜坡 |
| --- | ---: | ---: |
| 最大单步指令变化 | 3.600 rad/s | **0.040 rad/s** |
| 重新使能至双轮指令达到目标 | 0.000 ms | **179.980 ms** |

这里测量的是 RPDO 指令。物理轮速由 TPDO 反馈。独立的 `wbcan0` 回归中，20 轮全部观察到急停、Disable 和非零使能，最慢恢复至非零指令为 36.468 ms。[逐轮数据与计时起点](docs/phase9/report.md)

## 实时路径检查

首次配置时执行 `sudo ./scripts/setup_rt_limits.sh` 并重新登录。用 `ulimit -r -l` 检查实时优先级和锁定内存上限。默认实时组使用 FIFO 80，将控制线程和模拟器分别绑定到 CPU 1 和 2。手动启动时传入 `enable_rt:=true use_rviz:=false`。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
sudo apt install stress-ng
out=$(mktemp -d)
./scripts/audit_rt_env.sh > "$out/audit.json"
ros2 run robostack_benchmark run_jitter_benchmark.py \
  --samples 5000 --warmup 1000 --rt-guard --assert-rt-clean --out-dir "$out"
echo "$out"
```

- `--rt-guard` 在硬件读写、模拟器计算和收发期间检查堆操作、内存映射及文件打开。缺少报告、守卫从未进入或出现违规都会导致压测失败。
- `--assert-rt-clean` 要求模拟器主次缺页均为零，控制线程主缺页为零。可用 `--max-cm-minflt` 额外限制控制线程次缺页。
- `jitter_meta.json` 包含线程调度、守卫计数、缺页和上下文切换。两组 CSV 分别保存逐周期数据。

[Phase 10 虚拟机复测](docs/phase10/README.md)中，基线与实时组各采集 5,000 个间隔。两组均未命中违规入口，序号无缺口。控制线程的次缺页分别为 6 和 0，模拟器两组主次缺页均为 0。

这台 VMware 虚拟机运行通用内核，未启用 PREEMPT_RT。守卫只覆盖[列出的十个函数入口](docs/adr/004-rt-guard-enforcement.md)，无法排除所有阻塞行为。单轮测量也无法给出硬实时延迟上界。

## 性能与延迟分析

### 500 Hz 周期抖动

下表来自 [Phase 4 长时压测](docs/benchmark_report.md)。6 vCPU 虚拟机在 `stress-ng` 干扰下每组采集 **100,000 个周期**。该实验与上面的 Phase 10 守卫复测独立进行。

| 指标 | 基线 | 实时调优 |
| --- | ---: | ---: |
| 控制器超期告警 | 225 | 0 |
| CAN FD 绝对抖动 P99 | 1,834.48 µs | 189.48 µs |
| CAN FD 绝对抖动 P99.9 | 3,052.50 µs | 471.67 µs |

![CAN FD 周期抖动的经验分布与尾部对比](docs/benchmarks/jitter_cdf.svg)

### Fast DDS 与 Zenoh

在相同节点、QoS 和 200 Hz 发布频率下，按固定顺序测试三档载荷，合计 30,000 条正式样本，序号无缺口。下表仅描述该次同机测试。[CPU、内存与测量口径](docs/benchmark_report.md)

| 载荷 | Fast DDS P99 | Zenoh P99 |
| --- | ---: | ---: |
| 64 B | 273.81 µs | 432.42 µs |
| 4 KiB | 259.30 µs | 348.68 µs |
| 64 KiB | 317.21 µs | 453.34 µs |

<details>
<summary>展开中间件对照图、长时压测和绘图命令</summary>

![三档载荷下的中间件对照](docs/benchmarks/rmw_comparison.svg)

```bash
sudo apt install python3-matplotlib ros-jazzy-rmw-fastrtps-cpp ros-jazzy-rmw-zenoh-cpp
results=$(mktemp -d)
ros2 run robostack_benchmark run_jitter_benchmark.py \
  --interface vcan0 --samples 100000 --warmup 1000 --out-dir "$results"
ros2 run robostack_benchmark run_rmw_benchmark.py \
  --payloads 64,4096,65536 --rate 200 --samples 5000 --warmup 500 --out-dir "$results"
python3 scripts/plot_benchmarks.py --mode all \
  --baseline "$results/jitter_baseline.csv" --rt-tuned "$results/jitter_rt_tuned.csv" \
  --meta "$results/jitter_meta.json" --rmw-meta "$results/rmw_meta.json" --out-dir "$results"
```

</details>

### RoboTrace 长尾诊断

[无锁遥测实验](docs/robotrace/reports/phase5_6_diagnosis.md)记录了 306,157 帧发送数据，队列零丢弃。62 次长接收间隔中，60 次在进入发送函数前就已超过 2.5 ms。

[独立写调用复测](docs/phase10/timeline.md)中，`write` 入口、出口和直方图计数均为 6,796。4 个长间隔窗口均未命中 ≥500 µs 的写调用，原因仍未确定。按 [RoboTrace 指南](tools/robotrace/README.md) 分别采集调度事件和写延迟。

## 开发与验证

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_CLANG_TIDY=clang-tidy
colcon test --base-paths src --return-code-on-test-failure
colcon test-result --verbose
```

[CI 工作流](.github/workflows/ci.yml) 在 ROS 2 Jazzy 容器中检查格式、构建、静态分析以及 C++ 和无界面 Python 测试，在 Ubuntu runner 上单独编译内核模块。真实 CAN 闭环和特权 eBPF 实验在 Linux 测试机上执行。需要排除旧测试结果时，使用[独立构建目录](docs/phase10/README.md)。

[工程规范与阶段验收](docs/PROJECT_SPEC.md) · [实时调优设计](docs/adr/002-rt-tuning-strategy.md) · [协作规则](AGENTS.md) · [Apache-2.0 许可证](LICENSE)
