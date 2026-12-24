# Phase 9 虚拟机验收记录

2026-12-24，VMware Ubuntu 24.04.5，Linux 7.0.0-44-generic，ROS 2 Jazzy。
v2.2.0 验收基于 v2.1.0 开发。实验工作区将线速度上限设为 0.2 m/s，发布配置保留 1.0 m/s。黑匣子演示的直行指令为 0.18 m/s。
Release 构建完成，Colcon 汇总 127 项通过，含新增的 3 个恢复斜坡单测。

公开日志已隐去虚拟机主机名和工作区绝对路径。

## wbcan0 故障注入

16:04 的[逐轮记录](results.csv)和[汇总](report.md)覆盖 5 类故障，每类 4 轮。
全部 20 轮观察到零速急停、Disable 握手和双轮非零使能。
最慢急停为 58.586 ms，最慢恢复为 36.468 ms。断链和背压分别从请求 UP 和恢复 TX 开始计时。
恢复终点为双轮指令绝对值均超过 0.1 rad/s 的 Enable，完整斜坡时间另测。
4 轮背压均由探测套接字确认 ENOBUFS。

16:09 重新加载模块，接口 MTU 72，pfifo 上限 64 帧。[6 项专项测试](pytest.log)全部通过，
包括发帧后立即关闭套接字和 BUSOFF 错误帧。随后卸载模块。
[首次回归内核日志](regression-kernel.log)包含树外模块和未签名提示。
两次实验窗口均未发现 Oops、BUG 或引用计数警告。[复测内核日志](kernel.log)

## vcan0 黑匣子复测

使用原 MuJoCo 演示，按 0.18 m/s 和 0.05 m 轮半径计算，目标为 3.6 rad/s。
从有效 EMCY 后的首次 Disable 至重新 Enable 后 200 ms，逐对计算 RPDO 左右轮指令差的最大绝对值。
以下是两次独立采集的实测值。每次窗口内 RPDO 序号均连续。

| 采集目录（blackbox_records 下） | RPDO 帧 | 最大单步变化 (rad/s) | Enable 至双轮指令到达目标 (ms) |
| --- | ---: | ---: | ---: |
| demo_20261223_112640 | 841 | 3.600 | 0.000 |
| phase9_PwnPQsDn | 840 | 0.040 | 179.980 |

[恢复窗口指令](recovery.csv)以首次重新 Enable 为时间零点，目标容差为 0.0001 rad/s。
本轮最大单步变化降低 98.89%。此处测量指令，实际轮速由 TPDO 记录。
本次 EMCY 到零速 EStop 为 678.642 µs，随后 49.354 ms 双轮实测速度绝对值均不超过 0.08 rad/s。
历史记录的急停延迟为 110.812 µs。单次对照不足以判断差异来源。

本次记录含 15,601 帧 CAN、7,794 条 ROS 消息和 150 个资源采样点，三路容量淘汰均为零。
采集结束后，控制器响应 SIGINT 退出时 pal_statistics 报告两次 context invalid，
硬件停用、关闭和进程退出均成功。VMware 关闭 3D 加速，EGL 输出警告，回放解码确认 450 帧、15 秒。
完整 HTML、MCAP、原始 CSV 和 MP4 保留在虚拟机 blackbox_records/phase9_PwnPQsDn/fault_001/。

## 复现

完整 20 轮回归按 [ADR 003](../adr/003-wbcan-kernel-fault-injection.md) 执行。
仅复测专项及黑匣子时，确认没有其他进程使用虚拟总线，且 wbcan 尚未加载。
以下脚本保留 vcan0，专项日志写入 build/phase9/check-*，每次复测使用独立目录。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
./scripts/verify_phase9.sh
build/mj-env/bin/python tools/blackbox/run_blackbox_demo.py
```
