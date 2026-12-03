# CAN FD 协议规范

RoboStack-RT 在 SocketCAN 上使用四种轻量级报文。CAN ID 为 11 位标准标识符，表中偏移从载荷首字节开始。多字节字段采用小端序，浮点字段为 IEEE 754 binary32。建议将协议长度直接赋给 CAN FD 帧的 `len`。

| CAN ID | 报文 | 方向 | 有效载荷 | CAN FD 长度 | CRC32 |
| --- | --- | --- | ---: | ---: | --- |
| `0x101` | `RPDO_CMD` | 驱动 → 模拟器 | 20 B | 20 B | 覆盖 0–15 |
| `0x201` | `TPDO_FB` | 模拟器 → 驱动 | 28 B | 32 B | 覆盖 0–23 |
| `0x701` | `HEARTBEAT` | 双向 | 5 B | 5 B | 无 |
| `0x081` | `EMCY` | 模拟器 → 驱动 | 3 B | 3 B | 无 |

## 指令与反馈

| 帧 | 字节 | 字段 | 类型或含义 |
| --- | --- | --- | --- |
| RPDO | 0–3 | `seq` | uint32，帧序号 |
| RPDO | 4–7 | `left_vel_cmd` | float，rad/s |
| RPDO | 8–11 | `right_vel_cmd` | float，rad/s |
| RPDO | 12 | `ctrl_word` | uint8，0 禁用、1 使能、2 急停 |
| RPDO | 13–15 | 保留 | 编码写零 |
| RPDO | 16–19 | `crc32` | uint32 |
| TPDO | 0–3 | `seq` | uint32，帧序号 |
| TPDO | 4–7 | `left_pos` | float，rad |
| TPDO | 8–11 | `right_pos` | float，rad |
| TPDO | 12–15 | `left_vel` | float，rad/s |
| TPDO | 16–19 | `right_vel` | float，rad/s |
| TPDO | 20 | `status_word` | uint8，0 就绪、1 运行、2 故障 |
| TPDO | 21–23 | 保留 | 编码写零 |
| TPDO | 24–27 | `crc32` | uint32 |
| TPDO | 28–31 | DLC 对齐填充 | 编码写零 |

## 心跳与故障

| 帧 | 字节 | 字段 | 类型或含义 |
| --- | --- | --- | --- |
| HEARTBEAT | 0 | `node_state` | uint8，0 启动、1 预运行、2 运行、3 停止 |
| HEARTBEAT | 1–4 | `uptime_ms` | uint32，毫秒 |
| EMCY | 0–1 | `error_code` | uint16，`0x0000` 无错误、`0x1001` 看门狗超时、`0x1002` CRC 错误、`0x2001` 总线关闭 |
| EMCY | 2 | `error_reg` | uint8，错误寄存器 |

PDO 使用 IEEE 802.3 CRC32，反射多项式 `0xEDB88320`，初值与末尾异或均为 `0xFFFFFFFF`。ASCII `123456789` 的校验值为 `0xCBF43926`。

解码先检查指针和精确帧长，再检查 CRC（如适用）、枚举和浮点有限性。PDO 保留字节参与 CRC，TPDO 对齐填充位于 CRC 保护范围之外。解码失败时保留调用方的输出结构。 [公共接口](../src/robostack_protocol/include/robostack_protocol/codec.hpp)
