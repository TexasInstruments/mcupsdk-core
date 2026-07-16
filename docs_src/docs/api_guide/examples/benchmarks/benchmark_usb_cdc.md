# USB CDC Benchmark {#EXAMPLES_USB_CDC_BENCHMARK}

[TOC]

# Supported Combinations {#EXAMPLES_USB_CDC_BENCHMARK_COMBOS}

\cond SOC_AM261X

 Parameter      | Value
 ---------------|-----------
 CPU + OS       | r5fss0-0 freertos
 Toolchain      | ti-arm-clang
 Boards         | @VAR_BOARD_NAME_LOWER, @VAR_LP_BOARD_NAME_LOWER
 Example folder | examples/benchmarks/usb/usb_cdc_benchmark

\endcond

# Introduction

This benchmark measures USB CDC (Communications Device Class) performance for serial communication. CDC is commonly used for device-to-host communication and provides a standardized interface for serial protocols.

**Key Features:**
- TinyUSB CDC class driver implementation
- Measures throughput for TX, RX, and bidirectional modes
- Suitable for serial communication and control scenarios

# Building benchmark application

```bash
make -s -C examples/benchmarks/usb/usb_cdc_benchmark/am261x-lp/r5fss0-0_freertos/ti-arm-clang/
```

# Running benchmark application

1. Build and run the application on AM261x board
2. Connect the board to a host PC via USB
3. The device will enumerate as a serial port (COM port on Windows, /dev/ttyACM* on Linux)
4. Run the host script to perform benchmarking

```bash
python3 tools/usb_test_scripts/usb_cdc_benchmark_host.py --mode tx --duration 10
python3 tools/usb_test_scripts/usb_cdc_benchmark_host.py --mode rx --duration 10
```

## Output

```
[CDC BENCHMARK] USB CDC-ACM Throughput Benchmark - AM261x

[CDC BENCHMARK] USB enumeration complete
[CDC BENCHMARK] Waiting for host to initiate test...
[CDC BENCHMARK]   python3 usb_cdc_benchmark_host.py --mode tx
[CDC BENCHMARK]   python3 usb_cdc_benchmark_host.py --mode rx

[CDC BENCHMARK] Starting Test - Mode: Host-to-Device (RX)
[CDC BENCHMARK] Throughput : 14.13 MB/s (142.00 MB in 10.1 sec)
[CDC BENCHMARK] CPU Load   : total 52.93%  usb_task 28.47%  cdc_task 24.45%

[CDC BENCHMARK] Starting Test - Mode: Device-to-Host (TX)
[CDC BENCHMARK] Throughput : 22.82 MB/s (229.37 MB in 10.1 sec)
[CDC BENCHMARK] CPU Load   : total 79.98%  usb_task 45.07%  cdc_task 34.90%
```

## Result

For detailed USB CDC benchmark performance results, refer to \ref USB_BENCHMARKING_PERFORMANCE.