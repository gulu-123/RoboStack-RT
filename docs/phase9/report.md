# RoboStack-RT fault regression

- Time: 2026-12-24T16:04:49+08:00
- Kernel: 7.0.0-44-generic (x86_64)
- Python: 3.12.3
- ROS distro: jazzy
- ROS domain: 95
- RMW: default
- Backend: wbcan
- Interface: wbcan0 / CAN FD MTU 72
- Pass rate: 20/20 (100.0%)
- Limits: EStop 100 ms, recovery 1000 ms

Timing starts at userspace requests and ends at kernel CAN RX timestamps. For backpressure, EStop latency starts at the TX resume request. For link-down rounds, EStop latency is measured from the UP request. The first RPDO after UP must be EStop and the DOWN interval must be silent.

## Summary

| Fault | Passed | EStop mean/max (ms) | Recovery mean/max (ms) |
| --- | ---: | ---: | ---: |
| frame_drop | 4/4 | 57.269 / 58.427 | 33.939 / 34.042 |
| crc_error | 4/4 | 12.150 / 13.168 | 27.566 / 27.978 |
| link_down | 4/4 | 8.840 / 10.458 | 34.341 / 36.468 |
| kernel_delay_spike | 4/4 | 57.430 / 58.586 | 33.862 / 33.992 |
| tx_backpressure_enobufs | 4/4 | 7.103 / 8.033 | 34.093 / 34.402 |

## Rounds

| Round | Fault | EStop ms | Disable | Recovery ms | Pass | Notes |
| ---: | --- | ---: | --- | ---: | --- | --- |
| 1 | frame_drop | 56.224 | True | 34.042 | True | zero-speed EStop observed |
| 2 | crc_error | 12.733 | True | 27.969 | True | zero-speed EStop observed |
| 3 | link_down | 10.458 | True | 36.468 | True | no traffic during DOWN; latency measured from UP request |
| 4 | kernel_delay_spike | 56.654 | True | 33.859 | True | zero-speed EStop observed |
| 5 | tx_backpressure_enobufs | 8.033 | True | 34.031 | True | ENOBUFS observed; EStop timed from TX resume request |
| 6 | frame_drop | 56.927 | True | 33.875 | True | zero-speed EStop observed |
| 7 | crc_error | 13.168 | True | 27.978 | True | zero-speed EStop observed |
| 8 | link_down | 9.844 | True | 33.848 | True | no traffic during DOWN; latency measured from UP request |
| 9 | kernel_delay_spike | 56.929 | True | 33.936 | True | zero-speed EStop observed |
| 10 | tx_backpressure_enobufs | 6.410 | True | 34.402 | True | ENOBUFS observed; EStop timed from TX resume request |
| 11 | frame_drop | 58.427 | True | 33.935 | True | zero-speed EStop observed |
| 12 | crc_error | 11.128 | True | 27.964 | True | zero-speed EStop observed |
| 13 | link_down | 8.168 | True | 34.146 | True | no traffic during DOWN; latency measured from UP request |
| 14 | kernel_delay_spike | 57.552 | True | 33.992 | True | zero-speed EStop observed |
| 15 | tx_backpressure_enobufs | 6.178 | True | 34.153 | True | ENOBUFS observed; EStop timed from TX resume request |
| 16 | frame_drop | 57.497 | True | 33.904 | True | zero-speed EStop observed |
| 17 | crc_error | 11.571 | True | 26.354 | True | zero-speed EStop observed |
| 18 | link_down | 6.888 | True | 32.901 | True | no traffic during DOWN; latency measured from UP request |
| 19 | kernel_delay_spike | 58.586 | True | 33.662 | True | zero-speed EStop observed |
| 20 | tx_backpressure_enobufs | 7.791 | True | 33.785 | True | ENOBUFS observed; EStop timed from TX resume request |
