\page USB_BENCHMARKING_PERFORMANCE Performance Benchmarking

[TOC]

## Introduction

This section provides performance measurements for USB benchmarking examples on AM261x using TinyUSB stack. The benchmarks measure bulk transfer and different throughput for different data directions and operating modes to characterize USB High-Speed performance on the platform.

## Benchmarking Examples

The MCU+ SDK includes the following USB benchmarking examples:

| Example | Description | Location |
|---------|-------------|----------|
| USB Bulk Benchmark | Measures bulk transfer throughput using custom vendor class driver with large buffer transfers | `examples/benchmarks/usb/usb_bulk_benchmark/` |
| USB Vendor Benchmark | Alternative vendor class implementation using custom vendor class driver for performance measurements | `examples/benchmarks/usb/usb_vendor_benchmark/` |
| USB CDC Benchmark | CDC (Communications Device Class) performance measurements | `examples/benchmarks/usb/usb_cdc_benchmark/` |
| USB DFU Benchmark | DFU (Device Firmware Upgrade) class performance measurements | `examples/benchmarks/usb/usb_dfu_benchmark/` |
| USB NCM Benchmark | NCM (Network Control Model) class performance measurements | `examples/benchmarks/usb/usb_ncm_benchmark/` |

## Test Configuration

All USB benchmark tests on AM261x use the following base configuration:

SOC Details           | Values
----------------------|-----------------
Core                  | R5F (Main R5F0 Core 0)
Core Operating Speed  | 500 MHz
Memory Type           | MSRAM
USB Controller        | Synopsys DWC3
USB Speed             | High-Speed (480 Mbps)
USB Interface Type    | High-Speed USB 2.0
RTOS                  | FreeRTOS
Host PC Tool          | Custom Python script (pyusb)

## USB Bulk Transfer Performance

## Performance Results

**Test Configuration:**
- Transfer size: 16 KB buffers
- Duration: 10 seconds per test
- Packet Loss: 0% (all modes)

| Test Mode | Throughput | CPU Load | Notes |
|-----------|-----------|----------|-------|
| TX (Device→Host) | 39.31 MB/s | 7.19% | Single direction send |
| RX (Host→Device) | 36.41 MB/s | 9.96% | Single direction receive |
| Bidirectional | 37.71 MB/s | 8.77% | Sequential transfers (TX then RX) |

**Notes:**
- Theoretical maximum throughput: ~60 MB/s (USB 2.0 High-Speed)
- Bidirectional mode uses sequential transfers (device sends first, then host sends)

## USB Vendor Transfer Performance

TinyUSB built-in vendor class driver with standard FIFO-based transfers.

### Performance Results

| Test Mode | Throughput | CPU Load | Notes |
|-----------|-----------|----------|-------|
| TX (Device→Host) | 25.93 MB/s | ~42.2% | Using TinyUSB vendor class |
| RX (Host→Device) | 36.20 MB/s | ~10.3% | Using TinyUSB vendor class |
| Bidirectional | 29.33 MB/s | ~28.1% | Sequential transfers (TX then RX) |

**Notes:**
- TinyUSB vendor class uses standard FIFO-based transfers
- Performance differs from custom vendor class due to different buffer management strategies

## USB CDC Performance

CDC (Communications Device Class) for serial communication.

### Performance Results

| Test Mode | Throughput | CPU Load | Notes |
|-----------|-----------|----------|-------|
| TX (Device→Host) | 22.82 MB/s | 79.98% | Serial emulation mode |
| RX (Host→Device) | 14.13 MB/s | 52.93% | Receive mode |

**Notes:**
- CDC class provides serial communication interface
- Suitable for serial communication and control scenarios

## USB DFU Performance

DFU (Device Firmware Upgrade) class for firmware updates over USB.

### Performance Results

| Test Mode | Throughput | CPU Load | Notes |
|-----------|-----------|----------|-------|
| Upload (Device→Host) | 2.16 MB/s | 52.92% | Firmware upload from device |
| Download (Host→Device) | 1.62 MB/s | 51.78% | Firmware download to device |

**Notes:**
- Lower performance compared to bulk transfers due to protocol overhead
- Suitable for firmware update scenarios where speed is not critical

## USB NCM Performance

NCM (Network Control Model) class for network communication over USB with lwIP integration.

### Performance Results

| Test Mode | Throughput | Notes |
|-----------|-----------|-------|
| RX (Host→Device) | 13.21 MB/s | TCP server mode (device receiving) |
| TX (Device→Host) | 7.87 MB/s | TCP client mode (device sending) |

**Notes:**
- NCM provides network interface over USB with TCP/IP stack
- Suitable for network-over-USB applications

# See Also

\ref EXAMPLES_USB_BULK_BENCHMARK

\ref EXAMPLES_USB_VENDOR_BENCHMARK

\ref EXAMPLES_USB_CDC_BENCHMARK

\ref EXAMPLES_USB_DFU_BENCHMARK

\ref EXAMPLES_USB_NCM_BENCHMARK