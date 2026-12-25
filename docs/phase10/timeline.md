# RoboTrace 单轮时间线

范围 write TID 18552，异常帧 4，事件阈值 ≥500 μs。
窗口内共现不代表因果。双命中分别计数。未命中也可能来自未追踪路径。

|类别|帧数|
|---|---:|
|guest_sched_delay|0|
|syscall_write_stall|0|
|unexplained_in_guest (candidate: hypervisor_vcpu_preempt)|4|
|unpaired|0|

## 按较长间隔降序排列

### 1. seq=5986 · unexplained_in_guest (candidate: hypervisor_vcpu_preempt)
```text
tx_dt_us=3374.654 call_us=28.224 rx_dt_us=3387.590
606424807615 previous_before
606428182269 current_before
606428210493 current_after
```

### 2. seq=6865 · unexplained_in_guest (candidate: hypervisor_vcpu_preempt)
```text
tx_dt_us=3012.542 call_us=335.005 rx_dt_us=3226.915
608182796345 previous_before
608185808887 current_before
608186042066 WRITE_SPIKE 231us ret=72 cpu=1
608186143892 current_after
```

### 3. seq=6096 · unexplained_in_guest (candidate: hypervisor_vcpu_preempt)
```text
tx_dt_us=2863.681 call_us=21.881 rx_dt_us=2875.016
606644782515 previous_before
606647646196 current_before
606647668077 current_after
```

### 4. seq=6379 · unexplained_in_guest (candidate: hypervisor_vcpu_preempt)
```text
tx_dt_us=2522.727 call_us=14.499 rx_dt_us=2527.203
607210799131 previous_before
607213321858 current_before
607213336357 current_after
```


## write / sendto 延迟（µs）

@entries[1] = 6796，@exits[1] = 6796

| @write_lat_us | 次数 |
|---|---:|
| [0] | 4 |
| [1] | 100 |
| [2, 4) | 2150 |
| [4, 8) | 3558 |
| [8, 16) | 854 |
| [16, 32) | 103 |
| [32, 64) | 22 |
| [64, 128) | 1 |
| [128, 256) | 4 |
