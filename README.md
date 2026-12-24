# RoboStack-RT

RoboStack-RT 是基于 Ubuntu 24.04、ROS 2 Jazzy、`ros2_control` 与 Linux SocketCAN（CAN FD）的纯软件实时控制仿真与中间件基准测试平台。它在单台 Linux 主机上构建 **500 Hz 差速底盘控制闭环**，覆盖故障注入、自愈、调度压测与 RMW 对照。

![RoboStack-RT MuJoCo 500 Hz CAN FD Demo](docs/mujoco_demo.gif)

**v2.2.0 · Phase 9** 增加可选的 `wbcan` 内核故障注入驱动，并在故障恢复握手成功后平滑恢复轮速指令。默认闭环仍使用 `vcan0`，无需加载额外内核模块。

[Phase 9 验收数据](docs/phase9/README.md) · [wbcan 复现指南](docs/adr/003-wbcan-kernel-fault-injection.md) · [黑匣子回放](tools/blackbox/README.md) · [MuJoCo 演示](tools/mujoco_sim/README.md) · [实时性能基准](docs/benchmark_report.md) · [长尾诊断](docs/robotrace/reports/phase5_6_diagnosis.md)

## v2.2.0 里程碑与实测结果

| 阶段 | 实现 | 实测结果与边界 |
| --- | --- | --- |
| 1～4 · 实时控制 | Sans-I/O 协议、500 Hz 闭环、`mlockall`、`SCHED_FIFO(80)` 与分核 | `stress-ng` 负载下，控制器超期告警从 225 次降至 0 次，绝对抖动 P99 下降 89.67%。FastDDS 与 Zenoh 按固定顺序同机对照，共 30,000 条样本。 |
| 5 · 无锁遥测 | C++17 `SpscRingBuffer`、`acquire/release`、`alignas(64)` 与 CFS 后台写盘 | AB/BA/AB 对照共记录 306,157 帧，0 丢弃。开启后 P99 均值上升 4.59%，落在基线轮间范围。62 次 RX 长间隔中，60 次（96.77%）在进入 `send_rpdo` 前已超过 2.5 ms。 |
| 6 · RoboTrace | `bpftrace` 关联唤醒与上下文切换 | 101,553 次唤醒中 99.65% 在 16 µs 内上 CPU，未记录到可运行切出后再切入的样本。64 次异常均未命中 ≥500 µs 调度事件。宿主机 vCPU 抢占待验证。追踪轮 P99 增加 51.77 µs。 |
| 7 · MuJoCo | 通过 CAN FD 切换电机后端，支持交互窗口、轮速 HUD 和离屏录制 | 两轮演示均在 8.000 s 注入故障，9.504 s 确认轮速恢复，模拟器发送丢弃为 0。GIF 轮出现一次控制器超期告警。 |
| 8 · 机器人黑匣子 | 独立 C++ 节点旁路采集 CAN、ROS 2 和系统指标，故障前 10 s 与后 5 s 合并落盘 | 单次实测记录 15,601 帧 CAN、7,783 条 ROS 消息与 150 个资源采样点。EMCY 至零速 EStop 为 **110.812 µs**，再经 **49.853 ms** 双轮达到静止阈值。 |
| 9 · 内核故障注入与恢复斜坡 | `wbcan0` 按 CAN ID 注入故障，`CanHwCore` 在恢复握手后限制双轮指令变化 | 驱动专项 **6/6**、闭环回归 **20/20** 通过。独立黑匣子复测中最大单步变化从 **3.600 降至 0.040 rad/s**。 |

- **C++17** · Sans-I/O 分层 · `-Wall -Wextra -Wpedantic -Werror` · 驱动 `read()` / `write()` 热路径零堆分配
- **CAN FD** · 默认 `vcan0`，可选 `wbcan0`（MTU 72）· 显式小端序编解码与 CRC32 · 链路中断保活与故障自愈
- **Linux 实时化** · `SCHED_FIFO(80)` · `mlockall` · 控制线程与模拟器分核
- **可复现基准** · 内核 `SO_TIMESTAMPNS` · `stress-ng` · FastDDS 与 `rmw_zenoh` 对照

## 系统架构

```mermaid
flowchart LR
    B["robostack_bringup<br/>Launch · URDF · RViz2"]
    D["diff_drive_controller"]
    C["controller_manager<br/>500 Hz"]
    H["robostack_hw_can<br/>pluginlib · 故障自愈与恢复斜坡"]
    V["CAN FD · MTU 72<br/>默认 vcan0 · 可选 wbcan0"]
    F["debugfs · 故障注入"] -.->|仅 wbcan0| V
    M["robostack_motor_sim<br/>独立进程 · 500 Hz"]
    P["robostack_protocol<br/>帧定义 · 编解码 · CRC32"]

    D --> C --> H
    H <-->|指令 / 反馈| V
    V <-->|默认| M
    V <-->|vcan0 演示| MJ["tools/mujoco_sim<br/>Python · MuJoCo · 2 ms"]
    B --> D
    B --> C
    B --> M
    P -.-> H
    P -.-> M

    subgraph K["robostack_benchmark"]
        J["vcan_jitter_probe<br/>SO_TIMESTAMPNS"]
        Q["rmw_pub_node"] --> R["rmw_sub_node"]
    end
    V -.->|旁路采样 RPDO| J
    V -.->|CAN FD| BB["robostack_blackbox"]
    ROST["ROS 2 Topics"] -.-> BB
    SYS["/proc · 10 Hz"] -.-> BB
    BB -->|EMCY 触发| OUT["MCAP · CSV · JSON"]
    OUT --> OFF["HTML 诊断 · MuJoCo 回放"]
```

同一接口只启动一个电机后端。选择 MuJoCo 时通过 `launch_sim:=false` 关闭默认模拟器。控制指令与编码器反馈经虚拟 CAN 总线闭环。抖动探针旁路监听 RPDO。RMW 压测用独立的发布与订阅进程测量同机端到端延迟。

## 软件包

| 软件包 | 职责 | 依赖边界 |
| --- | --- | --- |
| `robostack_protocol` | 定义 RPDO、TPDO、Heartbeat、EMCY，提供小端序编解码和 CRC32 | 纯 C++17，**零 ROS 运行时依赖** |
| `robostack_motor_sim` | 模拟双轮惯性和编码器反馈，处理看门狗与故障锁存 | 依赖协议包与 Linux SocketCAN，**零 ROS 运行时依赖** |
| `robostack_hw_can` | 通过 pluginlib 接入 `ros2_control`，检测故障、握手复位并限制恢复指令变化 | 依赖协议包与 ROS 2 硬件接口，可独立于模拟器构建 |
| `robostack_bringup` | 安装 URDF、控制器参数、Launch 和 RViz2 配置 | 运行时组合驱动、模拟器和 ROS 2 控制组件 |
| `robostack_benchmark` | 采集 CAN FD 周期抖动和 RMW 延迟、CPU、RSS | 抖动探针独立于 ROS 运行时，RMW 节点使用 `rclcpp` / `std_msgs` |
| `robostack_blackbox` | 按故障窗口记录总线、ROS 2 消息和系统状态 | 独立进程，仅读取控制链路数据 |

可选模块 [kernel/wbcan](kernel/wbcan) 由 Kbuild 单独编译，不参与 Colcon 构建。

## 核心实测成果

### Phase 3 · 故障检测与自愈

`vcan0` 上的丢帧、CRC 错误和链路中断三类故障回归 **20/20 轮通过**。丢帧急停最慢 **51.99 ms**，CRC 错误急停最慢 **5.36 ms**。断链期间保留驱动与 SocketCAN 描述符，链路恢复后的首条 RPDO 为零速急停。故障清除到恢复非零速度最慢 **29.76 ms**，20 轮均观测到 `kDisable` 解锁握手。 [故障回归报告](docs/fault_regression_report.md)

### Phase 4 · 500 Hz 周期抖动

在 6 vCPU Ubuntu VM 上，以 `stress-ng --cpu 4 --vm 1 --vm-bytes 128M` 施压，Baseline 和 RT-Tuned **各采集 100,000 个周期**。控制器日志和总线采样提供两种独立的超期统计。 [压测报告](docs/benchmark_report.md#1-500-hz-can-fd-控制周期抖动)

| 指标 | Baseline | RT-Tuned | 降幅 |
| --- | ---: | ---: | ---: |
| `controller_manager` 超期告警 | 225 次 | 0 次 | 100% |
| CAN FD 周期绝对抖动 P99 | 1,834.48 µs | 189.48 µs | **89.67%** |
| CAN FD 周期绝对抖动 P99.9 | 3,052.50 µs | 471.67 µs | **84.55%** |

![CAN FD 周期抖动 ECDF 与尾部对比](docs/benchmarks/jitter_cdf.svg)

### Phase 4 · FastDDS 与 rmw_zenoh 同机对照

两套 RMW 共用节点、载荷与 QoS，在 200 Hz 下按固定顺序各测三档载荷，合计 **30,000 条正式样本，序号无缺口**。本轮 FastDDS 的三档 P99 均较低。 [完整延迟与资源数据](docs/benchmark_report.md#2-fastdds-与-rmw_zenoh-同机对照)

| 载荷 | FastDDS P99 | Zenoh P99 |
| --- | ---: | ---: |
| 64 B | 273.81 µs | 432.42 µs |
| 4 KiB | 259.30 µs | 348.68 µs |
| 64 KiB | 317.21 µs | 453.34 µs |

Zenoh 的 Pub+Sub 峰值 RSS 为 **52.76–53.05 MiB**，FastDDS 为 **59.64–60.09 MiB**。Zenoh 路由器的峰值 RSS 为 **15.30–15.37 MiB**，采样窗口内平均 CPU 占用按两位小数显示为 **0.00%**。Zenoh 三进程同一时点的合计峰值 RSS 为 **68.11–68.35 MiB**。

![FastDDS 与 Zenoh 对比](docs/benchmarks/rmw_comparison.svg)

### Phase 5 & 6 · 无锁遥测与 RoboTrace 内核观测

v1.1.0 增加按需开启的 SPSC 发送记录器与 eBPF 调度时间线。三轮开启记录的实验写入
306,157 帧，队列零丢弃。62 次长接收间隔中，60 次发送入口间隔已超过 2.5 ms。
独立调度追踪轮的 64 次异常均未命中 ≥500 µs 的调度事件，宿主机抢占尚待验证。
该轮 P99.9 比无追踪时高 209.061 µs，建议按需挂载。
详见[诊断报告](docs/robotrace/reports/phase5_6_diagnosis.md)与[复跑指南](tools/robotrace/README.md)。

### Phase 8 · 从故障帧到双轮停车

`robostack_blackbox` 包中的 `blackbox_node` 使用普通调度策略（SCHED_OTHER/CFS），不修改协议包和硬件接口。
节点通过 `rclcpp::GenericSubscription` 缓存序列化消息，使用 SocketCAN `SO_TIMESTAMPNS` 记录内核时间戳，并以 10 Hz 采样 `/proc`。
有效 EMCY 触发后保留前 10 s、补录后 5 s。后台线程用 `statvfs` 检查可用空间，低于 1 GiB 时拒绝写入，否则生成 rosbag2（MCAP）、CSV 和 JSON。写盘结束后冷却 20 s。

以下数据来自同一轮 `demo_20261223_112640/fault_001`，响应耗时仅使用同源 CAN 内核时间戳。

| 观测项 | 本轮结果 |
| --- | --- |
| 15 s 采集窗口 | CAN 15,601 帧（含 EMCY 0x1001），ROS 7,783 条，系统指标 150 点。三路容量淘汰累计 `[0, 0, 0]`。 |
| 后台异步落盘 | 从触发后 +5.000 s 到 +5.021 s，约 **21 ms**。 |
| 急停与停车 | 触发至零速 EStop **110.812 µs**。此后 **49.853 ms**，首帧 TPDO 显示双轮绝对速度均 ≤0.08 rad/s。 |
| 恢复指令 | `report.html` 检出重新 Enable 时轮速指令阶跃 **3.600 rad/s**。Phase 9 复测结果见下表。该值描述指令变化，实际轮速由 TPDO 单独记录。 |

离线工具用 TPDO 重建轮角和差速里程计轨迹，生成带相对时间轴、轮速与故障标记的 `replay.mp4`。
[采集参数与回放说明](tools/blackbox/README.md)

### Phase 9 · 内核故障注入与恢复斜坡

在 VMware Ubuntu 24.04.5、Linux 7.0.0-44-generic 上，`wbcan0` 分别注入丢帧、CRC 错误、断链、60 ms 延迟和发送背压，每类 4 轮。20 轮均观察到零速急停、零速 Disable 和非零 Enable，4 轮背压均捕获 `ENOBUFS`。
最慢急停为 **58.586 ms**，最慢恢复到非零指令为 **36.468 ms**。断链与背压的急停计时分别从请求恢复链路和恢复发送开始。[逐轮数据与计时口径](docs/phase9/report.md)

另用 `vcan0` 和 MuJoCo 复跑 Phase 8 黑匣子演示。下表比较从首次 Disable 到重新 Enable 后 200 ms 的 RPDO 指令，两个窗口均无序号缺口。

| 指标 | Phase 8 | Phase 9 |
| --- | ---: | ---: |
| 最大单步轮速指令变化 | 3.600 rad/s | **0.040 rad/s** |
| 重新 Enable 至双轮指令达到 3.6 rad/s | 0.000 ms | **179.980 ms** |

Xacro 将 `recovery_ramp_rate_rad_s2` 默认设为 20.0，核心库默认值 0.0 表示关闭。仅在恢复握手成功后从零起步，首次启动和急停不受斜坡限制。实际轮速由 TPDO 单独记录。[原始指令窗口](docs/phase9/recovery.csv) · [验收记录与实验边界](docs/phase9/README.md)

## 一键复现

以下命令在 Ubuntu 24.04 的仓库根目录运行，环境需已安装 ROS 2 Jazzy、Colcon 与 rosdep。

### 初始化、编译与测试

```bash
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
sudo apt install stress-ng python3-matplotlib ros-jazzy-rmw-fastrtps-cpp ros-jazzy-rmw-zenoh-cpp
sudo ./scripts/setup_vcan.sh
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --event-handlers console_direct+
colcon test-result --verbose
source install/setup.bash
```

新安装的 rosdep 可先运行一次 `sudo rosdep init`。

### 可选 · Phase 9 内核驱动专项测试

在空闲的 Ubuntu 测试虚拟机中运行。先确认 `wbcan` 尚未加载，并安装当前内核的匹配头文件。以普通用户启动脚本，按提示授权模块和接口操作。

```bash
sudo apt install build-essential linux-headers-$(uname -r) iproute2 python3-pytest
./scripts/verify_phase9.sh
```

脚本运行 6 项驱动测试，将日志保存在 `build/phase9/check-*/`，随后卸载 `wbcan` 并保留 `vcan0`。另按 [ADR 003](docs/adr/003-wbcan-kernel-fault-injection.md) 执行 20 轮内核故障回归。复测指令斜坡使用下方的黑匣子演示。

### 快速运行 · 黑匣子故障回放

完成上面的构建和环境加载后，按[黑匣子指南](tools/blackbox/README.md)准备 MuJoCo 环境、MCAP 插件和实时调度权限。确认 `vcan0` 空闲后运行：

```bash
source build/mj-env/bin/activate
python3 tools/blackbox/run_blackbox_demo.py
```

控制器激活后第 12 秒注入故障，脚本验证恢复握手和两路 ROS 消息覆盖范围，再生成报告与回放。输出位于 `blackbox_records/demo_*/fault_001/`，不随源码发布。

### 一键运行 MuJoCo 小车

完成上面的编译与环境加载后，按[安装指南](tools/mujoco_sim/README.md)准备 Python 环境。确认 `vcan0` 空闲，再从 Ubuntu 图形终端运行。

```bash
build/mj-env/bin/python tools/mujoco_sim/run_demo.py --viewer
```

无窗口录制可改用 `--record build/mujoco_demo.mp4`。演示依次执行前进、转向、故障制动、握手恢复和停车。物理步长为 2 ms，录制时先采样状态，控制结束后再渲染。顶部 GIF 已压缩为 12 FPS。

### 启动标准闭环与 RViz2

```bash
ros2 launch robostack_bringup bringup.launch.py
```

在另一终端进入仓库根目录，用带当前时间戳的速度指令驱动底盘。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic pub --rate 20 /diff_drive_controller/cmd_vel \
  geometry_msgs/msg/TwistStamped \
  '{header: auto, twist: {linear: {x: 0.25}, angular: {z: 0.4}}}'
```

### 启动实时模式

```bash
sudo ./scripts/setup_rt_limits.sh
```

重新登录 Ubuntu 后，在仓库根目录开启实时模式。默认 CPU 1 用于控制线程，CPU 2 用于模拟器，可通过 `cm_cpu_core` 和 `sim_cpu_core` 调整。

```bash
ulimit -r -l
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch robostack_bringup bringup.launch.py enable_rt:=true use_rviz:=false
```

在另一终端查看调度类、实时优先级和当前所在 CPU。

```bash
ps -eLo pid,tid,cls,rtprio,psr,comm | grep -E 'ros2_control|robostack_motor'
```

### 运行故障回归与基准压测

先停止手动启动的闭环、速度发布器和压测进程。以下脚本自行编排进程，复跑产物写入独立目录。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
sudo -v
results=$(mktemp -d)

./scripts/run_fault_regression.py --interface vcan0 --rounds 20 \
  --csv-out "$results/fault_regression_results.csv" \
  --report-out "$results/fault_regression_report.md"

ros2 run robostack_benchmark run_jitter_benchmark.py \
  --interface vcan0 --samples 100000 --warmup 1000 --out-dir "$results"

ros2 run robostack_benchmark run_rmw_benchmark.py \
  --payloads 64,4096,65536 --rate 200 --samples 5000 --warmup 500 \
  --out-dir "$results"

python3 scripts/plot_benchmarks.py --mode all \
  --baseline "$results/jitter_baseline.csv" \
  --rt-tuned "$results/jitter_rt_tuned.csv" --meta "$results/jitter_meta.json" \
  --rmw-meta "$results/rmw_meta.json" --out-dir "$results"
printf 'Results: %s\n' "$results"
```

## 文档导航

- [Phase 9 · 验收报告](docs/phase9/README.md) · [内核驱动设计与复现](docs/adr/003-wbcan-kernel-fault-injection.md)
- [Phase 8 · 黑匣子采集、故障报告与离线回放](tools/blackbox/README.md)
- [Phase 7 · MuJoCo 安装、交互仿真与录制](tools/mujoco_sim/README.md)

- [Phase 5 & 6 · 无锁遥测和内核归因报告](docs/robotrace/reports/phase5_6_diagnosis.md)
- [RoboTrace · A/B 压测、eBPF 采集与时间线回放](tools/robotrace/README.md)
- [工程任务书与阶段验收](docs/PROJECT_SPEC.md)
- [CAN FD 协议规范](docs/protocol_spec.md)
- [Phase 3 · vcan0 用户态故障回归报告](docs/fault_regression_report.md)
- [Phase 4 压测报告与原始数据索引](docs/benchmark_report.md)
- [实时化调优架构决策 ADR 002](docs/adr/002-rt-tuning-strategy.md)
- [仓库协作与实时安全规范](AGENTS.md)
