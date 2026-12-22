# RoboStack-RT · MuJoCo 差速底盘

![30 秒实测演示，前进、转向、故障制动和恢复](../../docs/mujoco_demo.gif)

运行下方 GIF 命令可生成上图。模型沿用原控制器的 0.34 m 轮距和 0.05 m 轮半径，
以球形万向轮支撑车尾。轮毂橙色标记显示转动。画面底部读取关节实际角速度。
仿真器只依赖 SocketCAN 和 MuJoCo，演示编排器额外使用 ROS 2 Jazzy。

## 安装与验证

在 Ubuntu 24.04 仓库根目录执行。若还没有编译工作区，先执行 colcon build。
项目中已有 build/mj-env 时可直接激活。确保当前没有其他控制进程使用 vcan0。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
sudo apt-get install -y python3-venv libegl-mesa0 libgl1-mesa-dri libglfw3 fonts-dejavu-core
python3 -m venv --system-site-packages build/mj-env
source build/mj-env/bin/activate
python -m pip install -r tools/mujoco_sim/requirements.txt
export PYTHONDONTWRITEBYTECODE=1
sudo ./scripts/setup_vcan.sh
MUJOCO_TEST_VCAN=vcan0 python -m pytest -q -p no:cacheprovider tools/mujoco_sim/test_can_protocol.py
```

不设置 MUJOCO_TEST_VCAN 时跳过真实总线测试。该测试会在指定的空闲虚拟接口
发送心跳和 Disable 帧。四类协议测试直接读取仓库中 C++ GoogleTest 的黄金字节向量。
推荐使用系统 Python 3.12 创建环境，使 rclpy 和系统消息定义可见。

## 图形桌面与无窗口录制

单独打开窗口时底盘会停在 READY，等待控制指令。关闭窗口后再启动一键演示。
若想手动控制，保持窗口运行，另开终端启动下面的 bringup 命令，并按根目录
README 发布 TwistStamped。任何时候都只启动一个电机端。

```bash
python tools/mujoco_sim/mujoco_motor_sim.py --interface vcan0 --viewer
# 仅手动联调时，在已 source install/setup.bash 的另一个终端执行
ros2 launch robostack_bringup bringup.launch.py launch_sim:=false use_rviz:=false
```

一键模式直接调用同一仿真器，启动原控制器并通过 /diff_drive_controller/cmd_vel
发送带时间戳的速度指令。请先关闭手动联调的两个进程。

```bash
python tools/mujoco_sim/run_demo.py --viewer
python tools/mujoco_sim/run_demo.py --record docs/mujoco_demo.gif
python tools/mujoco_sim/run_demo.py --record docs/mujoco_demo.mp4
```

无 DISPLAY 时自动选择 EGL。VMware 无 3D 加速时也可以显式指定
`MUJOCO_GL=egl python tools/mujoco_sim/run_demo.py --record docs/mujoco_demo.mp4`。
本次在 VMware 的 Mesa 环境中，EGL 启动时打印了 DRI2 警告，仍成功输出两种文件。
若 EGL 初始化失败，可安装 libosmesa6 后改用 MUJOCO_GL=osmesa。窗口模式需要可用的图形会话。

默认录制 30 秒，等待控制订阅端出现后开始计时。前进、左转、第 8 秒注入看门狗故障、
恢复、右转、原地旋转、弧线行驶、最后一秒发零速。可用 --inject-fault-after 更改注入时间。
演示将注入条件维持 1.5 秒，期间保持零目标并等待故障解除后的新 Disable。
验证实际收到 EStop、Disable 和重新使能后的轮速，以及故障期间两轮均低于 0.08 rad/s。
若验证失败则不发布演示文件。真实断令与 CRC 故障没有这段人为保持时间。

物理步长固定 0.002 秒，以 monotonic 调度。每秒采样 30 份关节和车体状态，
关闭总线与控制器后按时间顺序用 mujoco.Renderer 重建画面，避免软件编码占用控制周期。
文件在编码完成后原子替换。独立节点支持 --duration、--record 和 --inject-fault-after，
录制时默认 30 秒。Ctrl+C 或 SIGTERM 可结束独立采集并编码已收集的帧。
一键模式中途取消则停止控制进程组，保留旧成品。

## CAN FD 线格式

CAN FD 容器 72 字节，设置 FDF，标准帧，整数字段与 float32 均小端。
CRC32 反射多项式 0xEDB88320，初始与最终异或 0xFFFFFFFF，使用 zlib.crc32。

| ID | 数据长度 / DLC | 布局 |
|---|---|---|
| 0x101 | 20 / 11 | uint32 序号、两个轮速、控制字、3 字节保留、前 16 字节 CRC |
| 0x201 | 32 / 13 | 独立 uint32 序号、左右位置、左右速度、状态、3 字节保留、前 24 字节 CRC、4 字节尾填充 |
| 0x701 | 5 / 5 | 节点状态、uint32 运行毫秒 |
| 0x081 | 3 / 3 | uint16 错误码、错误寄存器 |

Enable=1 将目标限制在 ±20 rad/s。运行中有效 Enable 间隔严格超过 50 ms 时，
控制目标归零并发送 0x1001/0x01。CRC 错误锁存并单次发送 0x1002/0x02。
EStop=2 进入 Fault。Disable=0 清除锁存并转 Ready，随后 Enable 才可恢复。
每 50 ms 发送心跳，Ready、Running、Fault 分别映射至节点状态 1、2、3。
物理制动由速度执行器与接触动力学完成，不直接改写车体速度。

## 本次验证

Ubuntu 虚拟机使用 MuJoCo 3.17.0、Python 3.12、ROS 2 Jazzy。
两次录制均在 8.000 s 注入，9.504 s 观察到握手完成且轮速恢复，模拟器发送丢弃 0。
GIF 轮控制器记录一次 4.237539 ms 超时，MP4 轮日志无超时告警。
500 Hz 为配置目标，Python、VMware 与图形窗口均可能引入调度抖动。
独立图形冒烟使用 Xvfb。断令测试另通过真实 vcan0 验证了心跳、单次 EMCY 和恢复握手。
