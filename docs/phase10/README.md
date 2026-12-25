# Phase 10 · 实时路径检查与内核观测

2026-12-25 在 VMware Ubuntu 24.04 上复测。6 个 vCPU，内核 7.0.0-44-generic，ROS 2 Jazzy，GCC 13。
[环境记录](audit.json)显示 PREEMPT_RT 未启用、实时优先级上限 99、锁定内存不限，未暴露 CPU governor。
此环境没有 cyclictest，尚无物理机或 PREEMPT_RT 对照。[GitHub Actions](https://github.com/gulu-123/RoboStack-RT/actions/workflows/ci.yml) 分别检查 ROS 工作空间和内核模块。

## 运行时检查

Release 与 clang-tidy 全仓构建完成。在独立构建目录中 Colcon 汇总 72 项通过（包含 CTest 目标和 GoogleTest 报告），0 失败、0 跳过。
两个守卫测试目标分别覆盖故意违规及 10,000 周期正常传输、故障、恢复和异步发送记录。[正向守卫报告](guard_positive.json)
负向测试另验证了立即退出码 134。无 GUI、无 vcan 的 Python 测试 9 项通过，排除 1 项总线测试。

真实闭环使用 vcan0，每组 5,000 个正式采样间隔，预热 1,000 个间隔。两个进程单独预加载守卫。
下表的进入次数覆盖完整进程生命周期。缺页统计从各自预热 500 周期后开始。硬件在停止前收到采样请求，模拟器在退出循环后采样。
[压测元数据](jitter_meta.json) · [基线 CSV](jitter_baseline.csv) · [实时组 CSV](jitter_rt_tuned.csv)

| 组别 | 线程 | 守卫进入 | 违规 | 次缺页 | 主缺页 | 自愿切换 | 非自愿切换 |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 基线 | 控制线程 | 14,126 | 0 | 6 | 0 | 6,536 | 4,570 |
| 基线 | 模拟器 | 7,197 | 0 | 0 | 0 | 6,698 | 9 |
| FIFO 80 | 控制线程 | 14,080 | 0 | 0 | 0 | 6,514 | 0 |
| FIFO 80 | 模拟器 | 7,159 | 0 | 0 | 0 | 6,660 | 0 |

两组序号缺口均为 0。基线总线探针记录 86 次超期，控制器记录 8 条超期告警。实时组两项均为 0。
这是单轮冒烟验证，不能据此推出确定性延迟上界或守卫自身开销。见[检查范围与边界](../adr/004-rt-guard-enforcement.md)。

## Phase 6 write 探针复测

[内核原始输出](bpftrace.log) · [写入统计](write_meta.json) · [关联时间线](timeline.md)

独立采集 5,000 个 RPDO 间隔。探针覆盖预热和正式采集，统计同线程 write 和 sendto，包括心跳。
write 的入口和出口各 6,796 次，延迟直方图合计 6,796 次。记录到两次达到 200 µs 打印阈值的调用，分别耗时 200、231 µs，均返回 72 字节。
本轮 4 个长间隔窗口均未命中 ≥500 µs 写调用，原因未确定。不能据此推断宿主机抢占。

## 在仓库根目录复现

使用普通用户，确认 vcan0 空闲。仅接口初始化和 bpftrace 需要权限。首次构建后再加载工作空间。

```bash
source /opt/ros/jazzy/setup.bash
check=$(mktemp -d)
colcon build --base-paths src --build-base "$check/build" --install-base "$check/install" --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_CLANG_TIDY=clang-tidy
colcon test --base-paths src --build-base "$check/build" --install-base "$check/install" --return-code-on-test-failure
colcon test-result --test-result-base "$check/build" --verbose
source "$check/install/setup.bash"
sudo ./scripts/setup_vcan.sh
out=$(mktemp -d)
./scripts/audit_rt_env.sh > "$out/audit.json"
ros2 run robostack_benchmark run_jitter_benchmark.py --samples 5000 --warmup 1000 \
  --rt-guard --assert-rt-clean --out-dir "$out"
sudo -v
python3 tools/robotrace/experiments/run_robotrace_ebpf.py --probe write --samples 5000 \
  --threshold-us 200 --out-dir "$out/write"
echo "$out"
```

守卫打开时零进入、出现违规或缺少报告均会失败。缺页断言要求模拟器主次缺页为零、控制线程主缺页为零。
控制线程次缺页默认只记录，可配合 --assert-rt-clean 加 --max-cm-minflt 指定上限。
单独运行模拟器可设置 --rusage-out 或 ROBOSTACK_SIM_RUSAGE_PATH，命令行优先。项目 Launch 支持 ROBOSTACK_HW_RUSAGE_PATH。
两者使用不同的可写路径，并在预热完成后正常退出。强制终止不会生成完整报告。

物理机对照时在目标系统分别运行同一命令，使用独立输出目录。若安装了 rt-tests，可执行
`./scripts/audit_rt_env.sh --cyclictest` 追加 10 秒采样。保留内核配置、CPU 亲和性、负载和采样规模后再比较。
