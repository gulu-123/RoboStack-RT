# RoboTrace

用 RoboStack-RT 的 500 Hz 控制循环学习 eBPF，追踪超过 2.5 ms 的 RPDO 接收间隔。

[学习计划](../../docs/robotrace/learning_plan.md) · [实验笔记](../../docs/robotrace/learning_notes.md) · [报告](../../docs/robotrace/reports/)

以下命令在 Ubuntu 仓库根目录执行。当前仅搭好目录，探针和实验脚本随学习进度添加。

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

## 检查追踪环境

```bash
uname -r
bpftrace --version
sudo bpftrace --info
sudo bpftrace -lv 'tracepoint:sched:sched_wakeup'
sudo bpftrace -lv 'tracepoint:sched:sched_switch'
```

## 每轮独立留档

```bash
mkdir -p tools/robotrace/runs
run=$(mktemp -d "tools/robotrace/runs/$(date +%Y%m%d_%H%M%S)_rt_tuned_B01_XXXXXX")
echo "$run"
```

按实际组别替换 B01。A 关闭发送记录，B 开启。保留原始文件名，在 meta.json 中记录版本、工作区改动、内核、调度、负载、时钟和追踪开关。runs/ 由 Git 忽略，新克隆时按上面命令创建。报告只收录筛选后的图表和结论。

| 目录 | 内容 |
| --- | --- |
| bpftrace/ | 调度与系统调用探针 |
| analysis/ | 序号对齐、异常分类、统计和绘图 |
| experiments/ | 基线和 AB、BA、AB 实验编排 |
| tests/ | 正常、单帧推迟、序号缺失等合成样本及测试 |
