# ADR 003 · 基于 wbcan 的 CAN FD 故障注入

Phase 9，目标 v2.2.0。2026-12-24 已完成[虚拟机验收](../phase9/README.md)。

## 背景与选择

Phase 3 的 vcan 回归通过暂停模拟器和发送错误帧触发故障。它可以保留为轻量回归，
但无法精准修改正在传输的第 N 帧，也难以重复制造发送队列满。
新增独立的 wbcan 链路类型，保留原有协议、模拟器、非阻塞 SocketCAN 和 vcan 默认路径。
模块放在 kernel/wbcan，由 Kbuild 独立编译。

## 决策与后果

- 接口 UP 时创建 /sys/kernel/debug/wbcan/接口名/。enable 控制按 ID 的丢包、
  载荷异或和延迟。filter_can_id 为 0 时匹配全部。确定性丢包先于概率丢包。
  延迟为 delay_us 加均匀分布的正负 jitter_us，负值按零处理。
- 沿用 [Linux CAN 回环助手](https://github.com/torvalds/linux/blob/v6.8/include/linux/can/skb.h)
  管理发送 socket 引用。零延迟直接交给 netif_rx。其余帧按单调时钟截止时间排队，
  最多 256 帧，满时丢弃新帧。软中断定时器到期交付，接收前清除临时截止时间。
  DOWN 或删除设备会先禁止入队，再同步取消定时器、清空队列并撤销 debugfs。
- tx_pause 独立启停发送队列。初始化时配置 pfifo limit 64，队满时由
  [SocketCAN 发送路径](https://github.com/torvalds/linux/blob/master/net/can/af_can.c)
  返回 ENOBUFS。inject_bus_off 只注入错误帧，不改变链路状态。
  reset 清理延迟帧、参数和计数，恢复默认异或掩码 1，唤醒 TX。已进入 qdisc 的帧会继续发送。
- 恢复握手成功后从零限幅，核心默认关闭，Xacro 默认 20 rad/s²。
  实际步长由单调时钟决定，最多计入 50 ms。正常启动、急停和 Disable 不走斜坡。

## 虚拟机验收

在仓库根目录使用空闲总线。只给模块操作、专项测试和调试节点写入提权。
回归脚本通过 sudo -n 修改链路和写 debugfs，ROS 进程使用当前用户。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --base-paths src --return-code-on-test-failure
colcon test-result --verbose
source install/setup.bash
set -o pipefail
out=$(mktemp -d)
make -C kernel/wbcan
since=$(date '+%F %T')
sudo ./scripts/setup_wbcan.sh
sudo env WBCAN_TEST_IFACE=wbcan0 /usr/bin/python3 -B -m pytest -q -p no:cacheprovider tools/wbcan/test_wbcan.py 2>&1 | tee "$out/pytest.log"
sudo -v
./scripts/run_fault_regression.py --interface wbcan0 --backend auto --rounds 20 \
  --csv-out "$out/results.csv" --report-out "$out/report.md"
sudo ./scripts/teardown_wbcan.sh
sudo journalctl -k --since "$since" --no-pager
```

检查 6 个专项用例、5 类故障各 4 轮、Disable 握手和内核日志中是否有 Oops、BUG、引用计数异常。
回归时延起点是用户态注入请求，包含 sudo 开销，终点是内核收帧时间戳。
断链从 UP 请求起算，背压从恢复 TX 请求起算。背压由独立探测帧验证 ENOBUFS。
每轮结束均写 reset。CSV 和报告保存在上面的临时目录。

复核 Phase 8 的 3.600 rad/s 阶跃时沿用原演示的 vcan0，独立运行以下命令。
查看 fault_001/report.html 中从 Disable 到 Enable 后 200 ms 的最大变化及序号连续性。
20 rad/s² 在严格 2 ms 周期下对应 0.04 rad/s 每步，达到 3.6 rad/s 需要 180 ms。
这些是理论值，实际结果由本轮采集确定。

```bash
sudo ./scripts/setup_vcan.sh
build/mj-env/bin/python tools/blackbox/run_blackbox_demo.py
```
