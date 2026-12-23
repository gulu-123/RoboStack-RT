# RoboStack-RT · 故障黑匣子

黑匣子独立运行于 SCHED_OTHER，使用只读 SocketCAN 套接字与 ROS 2 通用订阅。
不改变控制包、协议包或模拟器。采集进程仍会消耗 CPU 与内存，实际干扰需通过同负载对照测量。

## 构建与测试

从工作区根目录执行。首次使用时先按[Phase 7 指南](../mujoco_sim/README.md)
准备带系统依赖的 build/mj-env。新工作区先编译原有包。

```bash
source /opt/ros/jazzy/setup.bash
# 已构建过上游包时
source install/setup.bash
colcon build --packages-select robostack_blackbox --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test --packages-select robostack_blackbox --return-code-on-test-failure
colcon test-result --test-result-base build/robostack_blackbox --verbose
find src/robostack_blackbox -type f \( -name '*.hpp' -o -name '*.cpp' \) -print0 | xargs -0 clang-format --dry-run --Werror
```

新工作区也可以用 `colcon build --packages-up-to robostack_blackbox robostack_bringup`。
需要 Jazzy 的 rosbag2_cpp、rosbag2_storage_mcap、rosbag2_py 和 ros2bag。

## 一键联调

先关闭其他 vcan0 控制进程。沿用已有 RT 权限（CPU 1 可用、FIFO 优先级 80、允许锁内存）。
仅创建接口需要 sudo，演示使用普通用户。脚本默认 ROS_DOMAIN_ID=96，已有环境设置优先。

```bash
sudo ./scripts/setup_vcan.sh
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source build/mj-env/bin/activate
python3 tools/blackbox/run_blackbox_demo.py
```

脚本在 blackbox_records/demo_时间戳/ 下保存日志和 fault_001/，也可用
`--out-dir blackbox_records/trial_01` 指定一个不存在的新目录。
先启动黑匣子，然后以 launch_sim:=false、enable_rt:=true 启动控制器。
编排进程调用 Phase 7 的 MuJoCo 仿真循环，控制器激活后开始计时，12 秒时
注入持续 1.5 秒的看门狗故障。确认停车、Disable 与恢复，再等待冷却事件，
关闭各进程组，运行 ros2 bag info，生成报告和视频。默认窗口为 15 秒，
整次命令还包含启动、20 秒冷却和软件渲染时间。

## 单独运行采集服务

```bash
source install/setup.bash
ros2 run robostack_blackbox blackbox_node --ros-args \
  -p interface:=vcan0 -p output_dir:=blackbox_records \
  -p pre_seconds:=10 -p post_seconds:=5 -p cooldown_seconds:=20 \
  -p min_free_mib:=1024 -p target_pid:=0
```

- target_pid=0 自动寻找唯一的 ros2_control_node。找不到或有多个候选时，
  可以指定目标 PID。RSS 或 CPU 缺测值用 -1 表示，报告排除这些值。
- IDLE 接受正确长度、合法非零错误码的标准 0x081 帧。POST_TRIGGER 固定历史左端，
  收满后窗后将缓存交给后台线程。DUMPING 和 COOLDOWN 拒绝追加触发。
  落盘完成后开始冷却。失败也进入冷却，避免反复尝试。
- 三路缓存上限分别是 65,536 帧、16,384 条序列化消息、2,048 个系统样本。
  单条 ROS 消息分配容量上限 16 KiB。达到容量先淘汰最旧记录。
  容量淘汰和超大消息按进程累计。增大时间窗时可能无法保留完整历史。
- ROS 订阅 /joint_states 与 /diff_drive_controller/cmd_vel，使用 SensorDataQoS。
  10 Hz 的 /proc 采样使用独立回调组。写盘前检查 statvfs，低于水位线则拒绝写入，
  不删除旧记录。metadata.json 最后发布，缺失表示未完成。关闭前应等待后窗采集完毕。
- 触发帧内核时间戳是 REALTIME 锚点。将读帧时配对测得的单调时间减去同域
  REALTIME 收帧至读取的延迟，估算触发单调锚点。ROS 按回调单调时间相对锚点的
  偏移写入 MCAP。系统指标使用单调时钟。CAN 响应时间只从同一 CAN CSV 的
  内核时间戳计算，不比较异域绝对值，同一 ID 内时间倒退或跨 ID 倒退超过 100 µs 时拒绝分析。不同发送端的小幅交错保留原始时间戳。

## 离线复核

将 fault 设为本次输出目录中的具体故障目录。以下步骤不需要 CAN 接口或正在运行的控制器。

```bash
fault=blackbox_records/trial_01/fault_001
ros2 bag info "$fault/rosbag"
python3 tools/blackbox/generate_report.py "$fault"
python3 tools/blackbox/replay_mujoco.py "$fault"
```

metadata.json 保存双锚点与计数，event_log.json 保存触发、后窗结束、写盘完成、
冷却解除。can_frames.csv 的 dlc 为 CAN FD 长度码，原始 payload 保存在 data_hex。
system_metrics.csv 的内存字段以 MiB 表示。report.html 内嵌 SVG，离线打开无需网络。
未加载 rosbag2_py 时仅省略 ROS 曲线。报告重新校验 PDO 的 CRC 与字段。

急停要求零速且控制字为 EStop，避免混入正常停车或 Disable。停车取急停后首次
双轮绝对速度均不超过 0.08 rad/s 的 TPDO。恢复检查从首个 Disable 到下一次
Enable 后 200 ms，任一轮相邻指令变化大于 1 rad/s 或 Disable 非零时提示。
CPU ≥90% 或可用内存低于 512 MiB 是筛查阈值。观察到的总线间隔不代表控制器内部耗时。

replay.mp4 使用实测 TPDO 轮角、轮速和状态，按相对时间插值，基座位置按轮半径
0.05 m、轮距 0.34 m 积分。以 mj_forward 更新几何位置，不重新求解动力学。
超过 50 ms 的反馈空档冻结画面并标记 DATA GAP。该回放不能重建打滑或外力引起的真实轨迹。
