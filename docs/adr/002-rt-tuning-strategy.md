# ADR 002 · Linux 实时化策略

## 背景

Phase 2 无界面闭环以 500 Hz 配置运行 10 分钟。RPDO 实测为 499.316 Hz，
Controller Manager 有 220 条周期超期告警。RPDO、TPDO 序号均连续。
下一阶段需要降低调度和缺页引起的尾部抖动。

## 备选与决策

考虑过修改上游 `ros2_control` 以控制调度，也考虑过通过系统与启动配置启用上游
已经提供的能力。选择外部参数化，便于保持 Jazzy 更新兼容并与普通模式进行对照。

- 6 vCPU 配置默认使用 `cpu1` 运行 Controller Manager、`cpu2` 运行电机模拟器，避开 `cpu0`。
- 两个循环分别设置 `SCHED_FIFO(80)` 和 `mlockall`。模拟器用 CLI 选项，
  Controller Manager 用 Jazzy 原生参数。
- 实时模式默认关闭。开启后，模拟器配置失败会退出，bringup 验证 Controller Manager
  的内存锁、线程优先级和亲和性后再启动控制器。
- 通过 `setup_rt_limits.sh` 为 `realtime` 组设置 `rtprio=99` 和无限 memlock，
  新登录会话通过 PAM 获取限制。

## 后果与边界

每个线程仍受宿主机 Hypervisor 的 vCPU 调度约束，Ubuntu VM 的实时上限弱于物理机
PREEMPT_RT。锁内存和分核有望显著降低 `stress-ng` 干扰下的 P99/P99.9 抖动。
后续将按相同负载量化对照结果，并记录实际调度类、优先级、CPU 掩码和锁内存量。
