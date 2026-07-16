# USB NCM Benchmark {#EXAMPLES_USB_NCM_BENCHMARK}

[TOC]

# Supported Combinations {#EXAMPLES_USB_NCM_BENCHMARK_COMBOS}

\cond SOC_AM261X

 Parameter      | Value
 ---------------|-----------
 CPU + OS       | r5fss0-0 freertos
 Toolchain      | ti-arm-clang
 Boards         | @VAR_BOARD_NAME_LOWER, @VAR_LP_BOARD_NAME_LOWER
 Example folder | examples/benchmarks/usb/usb_ncm_benchmark

\endcond

# Introduction

This benchmark measures USB NCM (Network Control Model) class performance. NCM is a networking protocol over USB that provides high-speed data transfer for network communication scenarios.

**Key Features:**
- TinyUSB NCM class driver implementation
- Bulk endpoint-based transfers for data communication
- Measures data throughput for networking scenarios
- Performance characterization for network-over-USB applications

# Building benchmark application

```bash
make -s -C examples/benchmarks/usb/usb_ncm_benchmark/am261x-lp/r5fss0-0_freertos/ti-arm-clang/
```

# Running benchmark application

1. Build and run the application on AM261x board
2. Connect the board to a host PC via USB
3. The device will enumerate as a network interface
4. Use network testing tools (ping, iperf, etc.) to measure throughput

```bash
ping 192.168.7.1
iperf -c 192.168.7.1 -t 10 -r
```

## Output

```
[NCM BENCHMARK] USB NCM Network Throughput Benchmark - AM261x

[NCM BENCHMARK] Network interface configured
[NCM BENCHMARK] Device IP: 192.168.7.1
[NCM BENCHMARK] DHCP server ready
[NCM BENCHMARK] DNS server ready
[NCM BENCHMARK] iperf TCP server ready on port 5001

[NCM BENCHMARK] Ready for network tests:
[NCM BENCHMARK]   ping 192.168.7.1
[NCM BENCHMARK]   iperf -c 192.168.7.1 -t 10 -r

[NCM BENCHMARK] TCP server test completed
[NCM BENCHMARK] Remote: 192.168.7.2:34290
[NCM BENCHMARK] Throughput : 13.21 MB/s (129.25 MB in 10.0 sec)

[NCM BENCHMARK] TCP client test completed
[NCM BENCHMARK] Remote: 192.168.7.2:5001
[NCM BENCHMARK] Throughput : 7.87 MB/s (76.86 MB in 10.0 sec)
```

## Result

For detailed USB NCM benchmark performance results, refer to \ref USB_BENCHMARKING_PERFORMANCE.
