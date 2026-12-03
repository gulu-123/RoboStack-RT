# RoboStack-RT Phase 3 fault regression

- Time: 2026-12-03T09:55:25+08:00
- Kernel: 7.0.0-44-generic (x86_64)
- Python: 3.12.3
- ROS distro: jazzy
- ROS domain: 95
- RMW: default
- Interface: vcan0 / CAN FD MTU 72
- Pass rate: 20/20 (100.0%)
- Limits: EStop 100 ms, recovery 1000 ms

Timing uses kernel CAN receive timestamps. For link-down rounds, EStop latency is measured from the UP request. The first RPDO after UP must be EStop and the DOWN interval must be silent.

## Summary

| Fault | Passed | EStop mean/max (ms) | Recovery mean/max (ms) |
| --- | ---: | ---: | ---: |
| frame_drop | 7/7 | 51.935 / 51.988 | 21.918 / 21.947 |
| crc_error | 7/7 | 5.255 / 5.362 | 21.113 / 21.220 |
| link_down | 6/6 | 8.941 / 9.779 | 28.938 / 29.764 |

## Rounds

| Round | Fault | EStop ms | Disable | Recovery ms | Pass | Notes |
| ---: | --- | ---: | --- | ---: | --- | --- |
| 1 | frame_drop | 51.923 | True | 21.894 | True | zero-speed EStop observed |
| 2 | crc_error | 5.296 | True | 21.206 | True | zero-speed EStop observed |
| 3 | link_down | 9.188 | True | 29.206 | True | no traffic during DOWN; latency measured from UP request |
| 4 | frame_drop | 51.919 | True | 21.947 | True | zero-speed EStop observed |
| 5 | crc_error | 5.362 | True | 21.190 | True | zero-speed EStop observed |
| 6 | link_down | 9.192 | True | 29.276 | True | no traffic during DOWN; latency measured from UP request |
| 7 | frame_drop | 51.865 | True | 21.946 | True | zero-speed EStop observed |
| 8 | crc_error | 5.346 | True | 21.220 | True | zero-speed EStop observed |
| 9 | link_down | 9.779 | True | 29.764 | True | no traffic during DOWN; latency measured from UP request |
| 10 | frame_drop | 51.974 | True | 21.922 | True | zero-speed EStop observed |
| 11 | crc_error | 4.891 | True | 20.730 | True | zero-speed EStop observed |
| 12 | link_down | 8.184 | True | 28.185 | True | no traffic during DOWN; latency measured from UP request |
| 13 | frame_drop | 51.914 | True | 21.919 | True | zero-speed EStop observed |
| 14 | crc_error | 5.266 | True | 21.116 | True | zero-speed EStop observed |
| 15 | link_down | 8.175 | True | 28.065 | True | no traffic during DOWN; latency measured from UP request |
| 16 | frame_drop | 51.960 | True | 21.901 | True | zero-speed EStop observed |
| 17 | crc_error | 5.280 | True | 21.146 | True | zero-speed EStop observed |
| 18 | link_down | 9.128 | True | 29.134 | True | no traffic during DOWN; latency measured from UP request |
| 19 | frame_drop | 51.988 | True | 21.899 | True | zero-speed EStop observed |
| 20 | crc_error | 5.343 | True | 21.185 | True | zero-speed EStop observed |
