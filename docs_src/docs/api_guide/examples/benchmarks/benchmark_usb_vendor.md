# USB Vendor Benchmark {#EXAMPLES_USB_VENDOR_BENCHMARK}

[TOC]

# Supported Combinations {#EXAMPLES_USB_VENDOR_BENCHMARK_COMBOS}

\cond SOC_AM261X

 Parameter      | Value
 ---------------|-----------
 CPU + OS       | r5fss0-0 freertos
 Toolchain      | ti-arm-clang
 Boards         | @VAR_BOARD_NAME_LOWER, @VAR_LP_BOARD_NAME_LOWER
 Example folder | examples/benchmarks/usb/usb_vendor_benchmark

\endcond

# Introduction

This benchmark measures USB High-Speed performance using TinyUSB's built-in vendor class driver. It serves as an alternative implementation to compare against the custom vendor class driver used in the USB Bulk Benchmark.

**Key Features:**
- TinyUSB vendor class driver implementation
- Standard TinyUSB FIFO-based transfers
- Measures sustained throughput in multiple modes

# Building benchmark application

```bash
make -s -C examples/benchmarks/usb/usb_vendor_benchmark/am261x-lp/r5fss0-0_freertos/ti-arm-clang/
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
[VENDOR BENCHMARK] USB Vendor Transfer Benchmark - AM261x

[VENDOR BENCHMARK] USB enumeration complete
[VENDOR BENCHMARK] Waiting for host to initiate tests...
[VENDOR BENCHMARK]   python3 tools/usb_test_scripts/usb_bulk_benchmark_host.py --mode in --duration 10
[VENDOR BENCHMARK]   python3 tools/usb_test_scripts/usb_bulk_benchmark_host.py --mode out --duration 10
[VENDOR BENCHMARK]   python3 tools/usb_test_scripts/usb_bulk_benchmark_host.py --mode bidir --duration 10

[VENDOR BENCHMARK] Starting Test - Mode: Device-to-Host (IN)
[VENDOR BENCHMARK] Throughput : 25.93 MB/s (260.61 MB in 10.1 sec)
[VENDOR BENCHMARK] CPU Load   : total 42.17%  usb_task 42.16%  vendor_task 0.00%

[VENDOR BENCHMARK] Starting Test - Mode: Host-to-Device (OUT)
[VENDOR BENCHMARK] Throughput : 36.20 MB/s (363.84 MB in 10.1 sec)
[VENDOR BENCHMARK] CPU Load   : total 10.33%  usb_task 10.32%  vendor_task 0.00%

[VENDOR BENCHMARK] Starting Test - Mode: Bidirectional
[VENDOR BENCHMARK] Throughput : 29.33 MB/s (294.72 MB in 10.1 sec)
[VENDOR BENCHMARK] CPU Load   : total 28.12%  usb_task 28.11%  vendor_task 0.00%
```

## Result

For detailed USB vendor class benchmark performance results, refer to \ref USB_BENCHMARKING_PERFORMANCE.

**Note:** TinyUSB vendor class performance differs from the custom vendor class driver due to different buffer management and transfer strategies.
