# RoboStack-RT · Phase 4 压测报告

## 环境与范围

- Ubuntu 24.04 VM，6 vCPU，Linux 7.0.0-44-generic，ROS 2 Jazzy。
- FastDDS RMW 安装版本：`8.4.4-1noble.20260911.100940`。Zenoh RMW 安装版本：`0.2.13-1noble.20261104.171211`。
- 抖动压测时间：2026-12-03T11:50:53+08:00。中间件压测时间：2026-12-03T12:18:59+08:00。
- 抖动实验测量虚拟 CAN 总线上相邻 RPDO 的接收间隔。中间件实验测量同一虚拟机内两个 ROS 2 进程之间的发布到回调延迟。

## 1. 500 Hz CAN FD 控制周期抖动

两组在 vcan0 上以相同负载运行。每组预热 1,000 帧，采集 100,000 个相邻周期。内核 SocketCAN 接收时间戳用于计算绝对抖动 `|dt − 2000 µs|`。

`stress-ng --cpu 4 --vm 1 --vm-bytes 128M --timeout 0`

Baseline 实际使用 CFS。RT-Tuned 使用 SCHED_FIFO(80) 与锁内存，Controller Manager 控制线程绑 CPU 1，模拟器绑 CPU 2。

| 组别 | 周期 | 序号缺口 | 平均周期 µs | P50 µs | P99 µs | P99.9 µs | Max µs | >2.5 ms 周期 | 控制器超期告警 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Baseline | 100,000 | 0 | 2015.761 | 31.183 | 1834.477 | 3052.504 | 8075.593 | 3522 | 225 |
| RT-Tuned | 100,000 | 0 | 2000.000 | 11.893 | 189.479 | 471.670 | 1613.639 | 42 | 0 |

本轮 RT-Tuned 将 P99 降低 **89.67%**、P99.9 降低 **84.55%**。仍观测到 42 个超过 2.5 ms 的周期。控制器日志与总线周期使用各自的统计口径。

![CAN FD 周期抖动 ECDF 与尾部对比](benchmarks/jitter_cdf.svg)

数据：[Baseline CSV](benchmarks/jitter_baseline.csv) · [RT-Tuned CSV](benchmarks/jitter_rt_tuned.csv) · [调度与采样元数据](benchmarks/jitter_meta.json)

## 2. FastDDS 与 rmw_zenoh 同机对照

同一对 C++17 节点使用相同的 ByteMultiArray 布局、200 Hz 频率与 Reliable / Volatile / Depth 10 QoS。发布端写入 CLOCK_MONOTONIC 时间戳，订阅端在回调入口读取同一时钟。延迟包含消息序列化、传输和执行器调度。

编排器按 FastDDS、Zenoh 的固定顺序执行，每组独立 ROS 域，每个载荷组合进行一次正式测量。每组预热 500 条并保留 5,000 条样本。Zenoh 使用独立的本机环回路由端口；本节没有施加 stress-ng 负载。

| RMW | 载荷 B | 样本 | 序号缺口 | P50 µs | P99 µs | P99.9 µs | Max µs |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| FastDDS | 64 | 5,000 | 0 | 99.766 | 273.814 | 506.880 | 2032.616 |
| Zenoh | 64 | 5,000 | 0 | 150.596 | 432.422 | 1801.754 | 2773.386 |
| FastDDS | 4096 | 5,000 | 0 | 108.377 | 259.298 | 677.345 | 2463.072 |
| Zenoh | 4096 | 5,000 | 0 | 126.411 | 348.684 | 920.501 | 1186.319 |
| FastDDS | 65536 | 5,000 | 0 | 115.884 | 317.213 | 1603.210 | 1709.972 |
| Zenoh | 65536 | 5,000 | 0 | 185.090 | 453.339 | 1650.300 | 1995.257 |

每约 0.2 秒读取一次 /proc。CPU 按共同观测窗口的累计 CPU 时间除以墙钟时间计算，100% 表示一个逻辑 CPU。观测从发布进程启动后开始，包含发现尾段与预热。合计 RSS 取同一时点各进程 RSS 之和的峰值，共享页可能在不同进程的 RSS 中重复计算。

| RMW | 载荷 B | Pub+Sub CPU % / 峰值 RSS MiB | 路由器 CPU % / 峰值 RSS MiB | 总 CPU % / 峰值 RSS MiB |
| --- | ---: | ---: | ---: | ---: |
| FastDDS | 64 | 2.82 / 59.77 | — | 2.82 / 59.77 |
| Zenoh | 64 | 3.60 / 52.76 | 0.00 / 15.35 | 3.60 / 68.11 |
| FastDDS | 4096 | 2.89 / 59.64 | — | 2.89 / 59.64 |
| Zenoh | 4096 | 3.10 / 52.81 | 0.00 / 15.37 | 3.10 / 68.18 |
| FastDDS | 65536 | 3.20 / 60.09 | — | 3.20 / 60.09 |
| Zenoh | 65536 | 4.30 / 53.05 | 0.00 / 15.30 | 4.30 / 68.35 |

![FastDDS 与 Zenoh 延迟、CPU 和峰值 RSS](benchmarks/rmw_comparison.svg)

原始数据：[RMW 元数据与进程资源](benchmarks/rmw_meta.json)。六份 CSV 如下：

- 64 B：[FastDDS CSV](benchmarks/rmw_fastdds_64B.csv) · [Zenoh CSV](benchmarks/rmw_zenoh_64B.csv)
- 4096 B：[FastDDS CSV](benchmarks/rmw_fastdds_4096B.csv) · [Zenoh CSV](benchmarks/rmw_zenoh_4096B.csv)
- 65536 B：[FastDDS CSV](benchmarks/rmw_fastdds_65536B.csv) · [Zenoh CSV](benchmarks/rmw_zenoh_65536B.csv)

## 结论

- 两种中间件共采集 30,000 条，观测区间内序号连续。64 / 4096 / 65536 B 的 P99 分别为 FastDDS **273.814 / 259.298 / 317.213 µs**，Zenoh **432.422 / 348.684 / 453.339 µs**。在本次同机固定负载测量中，FastDDS 三组 P99 更低。
- Zenoh 的 Pub+Sub 峰值 RSS 在三组均较低，计入路由器后总峰值 RSS 更高。峰值口径包含进程占用与共享库映射。
- 本轮结果用作当前虚拟机、版本和配置的对照基线。跨机网络、其他 RMW 配置和多次重复测量各有独立的验证口径。
