# USB DFU Benchmark {#EXAMPLES_USB_DFU_BENCHMARK}

[TOC]

# Supported Combinations {#EXAMPLES_USB_DFU_BENCHMARK_COMBOS}

\cond SOC_AM261X

 Parameter      | Value
 ---------------|-----------
 CPU + OS       | r5fss0-0 freertos
 Toolchain      | ti-arm-clang
 Boards         | @VAR_BOARD_NAME_LOWER, @VAR_LP_BOARD_NAME_LOWER
 Example folder | examples/benchmarks/usb/usb_dfu_benchmark

\endcond

# Introduction

This benchmark measures USB DFU (Device Firmware Upgrade) class performance. DFU is a standardized protocol for firmware updates over USB and is essential for device firmware management in production environments.

**Key Features:**
- TinyUSB DFU class driver implementation
- Bulk endpoint-based transfers
- Measures firmware download throughput
- Performance characterization for firmware update scenarios

# Building benchmark application

```bash
make -s -C examples/benchmarks/usb/usb_dfu_benchmark/am261x-lp/r5fss0-0_freertos/ti-arm-clang/
```

# Running benchmark application

1. Build and run the application on AM261x board
2. Connect the board to a host PC via USB
3. Run the dfu util tool

```bash
dfu-util -l
dfu-util -i 0 -a 0 -D firmware.bin
dfu-util -i 0 -a 0 -U firmware.bin
```

## Output

```
[DFU BENCHMARK] USB DFU Firmware Transfer Benchmark - AM261x

[DFU BENCHMARK] USB enumeration complete
[DFU BENCHMARK] Ready to receive DFU commands from host
[DFU BENCHMARK] Example commands:
[DFU BENCHMARK]   dfu-util -D firmware.bin    (download)
[DFU BENCHMARK]   dfu-util -U firmware.bin    (upload)

[DFU BENCHMARK] Upload started (sending firmware blocks)...
[DFU BENCHMARK] Upload (Device to Host) completed
[DFU BENCHMARK] Throughput : 2.16 MB/s (16.00 MB in 7.4 sec)
[DFU BENCHMARK] CPU Load   : total 52.92%  usb_task 52.91%  dfu_task 0.00%

[DFU BENCHMARK] Download started, block size: 4096 bytes
[DFU BENCHMARK] Download (Host to Device) completed
[DFU BENCHMARK] Throughput : 1.62 MB/s (16.00 MB in 9.9 sec)
[DFU BENCHMARK] CPU Load   : total 51.78%  usb_task 51.77%  dfu_task 0.00%
```

## Result

For detailed USB DFU benchmark performance results, refer to \ref USB_BENCHMARKING_PERFORMANCE.