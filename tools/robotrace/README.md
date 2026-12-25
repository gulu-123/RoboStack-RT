# RoboTrace

用 RoboStack-RT 的 500 Hz 控制循环学习 eBPF，追踪超过 2.5 ms 的 RPDO 接收间隔。

[学习计划](../../docs/robotrace/learning_plan.md) · [实验笔记](../../docs/robotrace/learning_notes.md) · [报告](../../docs/robotrace/reports/)

以下命令在 Ubuntu 仓库根目录执行。Phase 5 采集用户态数据，Phase 6 对齐内核事件。

## 复核历史数据

先预测长间隔的数量和下一间隔的变化，再运行以下命令。只读取仓库中的历史 CSV。

```bash
python3 - <<'PY'
import csv
with open("docs/benchmarks/jitter_rt_tuned.csv") as f:
    rows = list(csv.DictReader(f))
dt = [float(row["dt_us"]) for row in rows]
print("总间隔", len(dt), "长间隔", sum(x > 2500 for x in dt))
print("长后接短", sum(x > 2500 and y < 2000 for x, y in zip(dt, dt[1:])))
for i, row in enumerate(rows[:-1]):
    if row["sample_idx"] in {"8996", "14720"}:
        print(row["sample_idx"], "相邻间隔与合计 (ms)", dt[i]/1000, dt[i+1]/1000, (dt[i]+dt[i+1])/1000)
PY
```

## Phase 5 · 500 Hz 用户态发送遥测

以下命令从 Ubuntu 仓库根目录运行。先确认 vcan0 上没有其他控制任务。
编排器复用仓库内的 run_jitter_benchmark.py，要求 CPU 1 和 2 可用、
FIFO 优先级 80、可锁内存、已安装 stress-ng。用普通用户运行实验。

```bash
source /opt/ros/jazzy/setup.bash
sudo ./scripts/setup_vcan.sh
find src/robostack_hw_can -name '*.hpp' -o -name '*.cpp' | xargs clang-format --dry-run --Werror
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test --packages-select robostack_hw_can --return-code-on-test-failure
colcon test --return-code-on-test-failure
colcon test-result --verbose

runner=tools/robotrace/experiments/run_robotrace_ab.py
python3 "$runner" --samples 2500 --rounds AB
python3 "$runner" --samples 100000 --warmup 1000 --rounds AB,BA,AB
```

默认每次调用新建 runs 下的时间戳目录。也可指定尚不存在的 --out-dir。
每轮保留 bringup、负载和探针日志，rx_01A.csv、rx_02B.csv 等原始数据和
summary.json。B 组另有 tx_02B.csv、aligned_02B.md 与 aligned_02B.json。
第二轮 BA 的编号接续为 03B、04A。复核某次实验时，将 run 设为打印的目录。

```bash
python3 tools/robotrace/analysis/align_tx_rx.py \
  --tx-csv "$run/tx_02B.csv" --rx-csv "$run/rx_02B.csv" \
  --threshold-us 2500 --out-json "$run/recheck.json"
```

### 数据采集

- A 移除 ROBOSTACK_TX_TRACE_PATH。B 仅在启动 bringup 时传入绝对 CSV 路径。
  手动设置时每次激活会重新打开并截断指定文件，使用独立路径。关闭时仅保留分支。
- 记录周期性 RPDO，跳过心跳、激活与停用帧。生产者先写数据再 release 发布，
  消费者 acquire 后读取，完成拷贝再 release 归还槽位。8192 槽满时丢弃新记录。
- 后台线程显式使用 SCHED_OTHER、优先级 0，每 5 ms 批量消费。停用时先发 Disable，
  再停止线程并清空队列。用 Ctrl+C 正常结束。若缺失退出计数、落盘失败或
  行数不符，B 轮报错。脚本对各独立进程组先发 SIGINT，再按需发送 SIGTERM。
- RX 探针先预热，TX 包含采样窗口外记录。仅比较同轮连续的相邻序号，
  按 uint32 回绕。首行 seq_gap 为零时推算前一序号并核对 TX。
  TX 的纳秒差在整数域计算，RX 使用内核接收间隔。禁止直接相减两端绝对时间。
- tx_gaps 和 rx_gaps 是各自流中的前向序号缺口，重复、发送失败、时钟回退、
  时间戳与间隔不符会影响配对。正向系统时钟跳变可能无法与真实延迟区分。
  dropped_count 来自记录器退出日志，不能用序号缺口代替。

### 判读

P50、P99、P99.9、Max 为接收间隔偏离 2000 μs 的绝对值。长间隔只数
RX > 2500 μs。按轮比较 A/B 波动，先核对有效配对率、缺口和丢弃数。
冒烟只验证流程。正式对照每轮约 202 秒，六轮至少约 20 分钟。
预先约定允许退化的幅度后再评估，脚本不自动宣告性能等价。

| 长间隔观测 | 分类 |
|---|---|
| 证据不全或不连续 | 无法判断 |
| TX 入口间隔超过阈值 | 发送前已晚 |
| TX 入口间隔未超阈值且本次调用超过 500 μs | 发送调用拉长 |
| 其他可配对长间隔 | 传输/接收侧拉长 |

这些分类给出调查顺序。多个阶段可能共同贡献延迟，单靠入口间隔与调用耗时
无法确认发生了抢占、套接字排队或接收端延迟。JSON 保留所有长间隔，
Markdown 按接收间隔降序展示前十条。

## Phase 6 · 内核事件与 TX 窗口

[诊断报告模板和 Phase 5 复核](../../docs/robotrace/reports/phase5_6_diagnosis.md)

在 Ubuntu 普通用户终端执行。先核对脚本及本机字段，再授权 bpftrace。
不要用 sudo 启动整个 ROS 工作区。若凭据过期，在同一个终端重新执行 sudo -v。

```bash
cd ~/workspaces/RoboStack-RT
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ip -details link show vcan0 || sudo ./scripts/setup_vcan.sh
uname -r
bpftrace --version
sudo -v
sudo bpftrace --info
sudo bpftrace -lv 'tracepoint:sched:sched_wakeup'
sudo bpftrace -lv 'tracepoint:sched:sched_switch'
sudo bpftrace -lv 'tracepoint:raw_syscalls:sys_enter'
sudo bpftrace -lv 'tracepoint:raw_syscalls:sys_exit'
sudo bpftrace -d tools/robotrace/bpftrace/sched_latency.bt "$$" 500
sudo bpftrace -d tools/robotrace/bpftrace/write_latency.bt "$$" 200
```

核对 pid、prev_pid、next_pid、prev_state、prev_comm、next_comm、id 和 ret。
本机 7.0.0-44-generic 内核头文件的 TASK_REPORT_MAX 为 256。
其他内核请核对 include/trace/events/sched.h 与 include/linux/sched.h。
prev_state 为 0 或 256 时跟踪可运行切出，0 可能包含主动让出。
EVENT 中 prev_comm 是切入前线程，SWITCH_OUT 用同一结束时间补充切出状态与接替者。

### 发送探针自检

当前 CanFdSocket 使用 ::write。write_latency.bt 通过 raw_syscalls 观察原生 x86-64
的 write（1）与 sendto（44），其他 ABI 需先适配。先跑 5000 周期，
采集器将 @entries[1]、@exits[1] 与 @write_lat_us 写入 meta.json 和 timeline.md。缺失、零计数或空直方图会报错。见[Phase 10 复测](../../docs/phase10/README.md)。
READY 和 END 仅表示探针生命周期。若计数为空，检查实际写线程与 ABI，
不能把未采集当作零延迟。两种调用共用直方图，包含同线程非 RPDO 写入。
raw_syscalls 在过滤前覆盖系统调用入口与返回，需重新测量追踪开销。

```bash
sudo -v
python3 tools/robotrace/experiments/run_robotrace_ebpf.py --samples 5000 --probe write --threshold-us 200
```

### 采集

```bash
runner=tools/robotrace/experiments/run_robotrace_ebpf.py
sudo -v
python3 "$runner" --samples 5000 --probe sched
sudo -v
python3 "$runner" --samples 100000 --warmup 1000 --probe sched --compare-overhead
sudo -v
python3 "$runner" --samples 100000 --warmup 1000 --probe write --threshold-us 200 --compare-overhead
```

使用 Phase 5 虚拟机环境和同一份 RT-Tuned 配置。脚本优先尝试直接执行，再试 sudo -n。
需要能够读字段、编译并挂载探针，仅有 CAP_BPF 未必足够。
探针启动前先核对控制进程下唯一 FIFO/80、CPU 1 线程并验证锁内存，采集后再次检查。
若候选有多个则停止。出现 Attaching 与 READY 后再等 1 秒开始接收采样。
正常结束或 Ctrl+C 时先向探针进程组发送 SIGINT，等待 END 与直方图，
再清理 ROS 和 stress-ng。缺少退出标记或直方图时检查 bpftrace.log。

每个 --out-dir 必须是新目录。默认在 runs 下按时间创建。
开启 --compare-overhead 后 baseline/ 和 traced/ 均启用 TX，只有后者挂载探针。
两者各生成 meta.json、tx.csv、rx.csv、启动和负载日志。追踪组另存
bpftrace.log 和 timeline.md。单轮差值只描述当次波动，不做显著性推断。

### 回放

将 run 设为控制台打印的追踪目录，对照模式下包含 traced 后缀。

```bash
python3 tools/robotrace/analysis/correlate_timeline.py \
  --tx-csv "$run/tx.csv" --rx-csv "$run/rx.csv" \
  --bpf-log "$run/bpftrace.log" --threshold-us 2500 \
  --out-md "$run/replay.md"
```

- 采集器 --threshold-us 控制打印，默认 500，允许 1 至 500。write 推荐 200。
  低于 500 μs 的事件只提供上下文。分析器同名参数控制 TX 或 RX 长间隔，默认 2500。
- [bpftrace 0.20.2 时钟说明](https://github.com/bpftrace/bpftrace/blob/v0.20.2/docs/reference_guide.md)
  中裸 nsecs 默认是 boot。两个探针显式用 nsecs(monotonic)，避免休眠偏差。
  RX 仅用于序号配对和自身间隔，窗口为前一帧入口到当前帧返回，包含两端，不加容差。
- 只分析同一轮。按事件结束 ns 匹配，窗口相交时同一事件可出现在多帧。
  调度和 write 分轮观测，禁止合并不同轮次的事件。write 还包含同线程心跳或其他写入。
  时间线列出命中事件，终端展示前五帧，Markdown 保存全部。
- 无命中保留 unexplained_in_guest，宿主机抢占只是候选。
  无可靠配对记 unpaired。空日志、丢事件、缺失成对标记或窗口越界时不要据此归因。
