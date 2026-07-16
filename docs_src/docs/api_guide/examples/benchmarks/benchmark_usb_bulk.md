# USB Bulk Benchmark {#EXAMPLES_USB_BULK_BENCHMARK}

[TOC]

# Supported Combinations {#EXAMPLES_USB_BULK_BENCHMARK_COMBOS}

\cond SOC_AM261X

 Parameter      | Value
 ---------------|-----------
 CPU + OS       | r5fss0-0 freertos
 Toolchain      | ti-arm-clang
 Boards         | @VAR_BOARD_NAME_LOWER, @VAR_LP_BOARD_NAME_LOWER
 Example folder | examples/benchmarks/usb/usb_bulk_benchmark

\endcond

# Introduction

This benchmark measures USB High-Speed bulk transfer performance using a custom vendor class driver that optimizes for maximum throughput. It tests device-to-host (IN), host-to-device (OUT), and bidirectional transfer modes.

**Key Features:**
- Custom vendor class driver with 16 KB buffer transfers
- Bypasses TinyUSB FIFO limitations for optimal performance
- Measures sustained throughput in three modes: TX, RX, and bidirectional

# Building benchmark application

```bash
make -s -C examples/benchmarks/usb/usb_bulk_benchmark/am261x-lp/r5fss0-0_freertos/ti-arm-clang/
```

# Running benchmark application

1. Build and run the application on AM261x board
2. Connect the board to a host PC via USB
3. Run the host test script:

```bash
python3 tools/usb_test_scripts/usb_bulk_benchmark_host.py --mode in --duration 10
python3 tools/usb_test_scripts/usb_bulk_benchmark_host.py --mode out --duration 10
python3 tools/usb_test_scripts/usb_bulk_benchmark_host.py --mode bidir --duration 10
```

## Output

```
[BULK BENCHMARK] USB Bulk Transfer Benchmark - AM261x

[BULK BENCHMARK] USB enumeration complete
[BULK BENCHMARK] Waiting for host to initiate tests...
[BULK BENCHMARK]   python3 tools/usb_test_scripts/usb_bulk_benchmark_host.py --mode in --duration 10
[BULK BENCHMARK]   python3 tools/usb_test_scripts/usb_bulk_benchmark_host.py --mode out --duration 10
[BULK BENCHMARK]   python3 tools/usb_test_scripts/usb_bulk_benchmark_host.py --mode bidir --duration 10

[BULK BENCHMARK] Starting Test - Mode: Device-to-Host (IN)
[BULK BENCHMARK] Throughput : 39.31 MB/s (395.08 MB in 10.1 sec)
[BULK BENCHMARK] CPU Load   : total 7.19%  usb_task 7.18%  bulk_task 0.00%

[BULK BENCHMARK] Starting Test - Mode: Host-to-Device (OUT)
[BULK BENCHMARK] Throughput : 36.41 MB/s (365.91 MB in 10.1 sec)
[BULK BENCHMARK] CPU Load   : total 9.96%  usb_task 9.95%  bulk_task 0.00%

[BULK BENCHMARK] Starting Test - Mode: Bidirectional
[BULK BENCHMARK] Throughput : 37.71 MB/s (379.03 MB in 10.1 sec)
[BULK BENCHMARK] CPU Load   : total 8.77%  usb_task 8.76%  bulk_task 0.00%
```

## Result

For detailed USB bulk benchmark performance results including throughput measurements, transfer size impact, and optimization analysis, refer to \ref USB_BENCHMARKING_PERFORMANCE.
