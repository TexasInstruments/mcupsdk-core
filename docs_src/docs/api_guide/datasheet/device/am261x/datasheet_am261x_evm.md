#  Datasheet {#DATASHEET_AM261X_EVM}

[TOC]

## Introduction

This datasheet provides the performance numbers of various device drivers in MCU PLUS SDK for AM261x

## Generic Setup details

SOC Details             | Values
------------------------|------------------------------
Core                    | R5F
Core Operating Speed    | 500 MHz (AM261x-LP)
Cache Status            | Enabled
Device Type             | HSFS

Optimization Details    | Values
------------------------|------------------------------
Build Profile           | Release
R5F Compiler flags      | -mcpu=cortex-r5 -mfloat-abi=hard -mfpu=vfpv3-d16 -Wall -Werror -g -mthumb -Wno-gnu-variable-sized-type-not-at-end -Wno-unused-function -Os
R5F Linker flags        | -Wl,--diag_suppress=10063 -Wl,--ram_model -Wl,--reread_libs
Code Placement          | MSRAM
Data Placement          | MSRAM

## Performance Numbers

### SBL OSPI MULTICORE ELF performance

- Software/Application used           : sbl_ospi_multicore_elf and ipc_notify_echo
- Size of sbl_ospi mcelf image        : 349 KB
- Size of ipc_notify_echo             : 58 KB

Boot time breakdown                     |   Time (us)
----------------------------------------|--------------
ROM : init + SBL load from flash        |   22400
SBL : System Init                       |   434
SBL : Drivers_open                      |   89
SBL : LoadHsmRtFw                       |   6292
SBL : Board_driversOpen                 |   4915
SBL : CPU Load                          |   4571
SBL : SBL End                           |   10
SBL : Total time taken                  |   16314

- Please note that the total time taken provided at the end is not including the ROM boot time.

### SBL OSPI SWAP performance

- Software/Application used           : sbl_ospi_swap and hello_world
- Size of sbl_ospi mcelf image        : 356 KB
- Size of hello_world                 : 5 KB

Boot time breakdown                     |   Time (us)
----------------------------------------|--------------
ROM : init + SBL load from flash        |   22400
SBL : System Init                       |   434
SBL : Drivers_open                      |   89
SBL : LoadHsmRtFw                       |   6292
SBL : Board_driversOpen                 |   4910
SBL : CPU Load                          |   3528
SBL : SBL End                           |   5
SBL : Total time taken                  |   15262

- Please note that the total time taken provided at the end is not including the ROM boot time.

### SBL OSPI Fastboot performance

Please check out the secure boot times using the boot time calculator tool <a href="../boottime_calculator/index.html">here</a>. 

### MCAN performance

- Internal loopback mode of operation
- Software/Application used : test_mcan
- Memory Mode               : TX Buffer Mode, RX FIFO Mode
- MCAN CLK                  : 80MHz
- CPU                       : R5F

#### Theoretical Rate Calculation

Frame Type              | Arbitration BitRate(Mbps) | Data BitRate(Mbps)  | Arb Phase bits  | Data Phase bits | Throughput (Msg/Sec)
------------------------|---------------------------|---------------------|-----------------|-----------------|---------------------
CAN FD STANDARD FORMAT  | 1                         | 5                   |  27             | 538             | 7430
CAN FD EXTENDED FORMAT  | 1                         | 5                   |  46             | 538             | 6510

#### Actual Numbers

Frame Type             | Arbitration BitRate(Mbps) | Data BitRate(Mbps) | Theoretical Throughput (Msg/Sec) | Actual Throughput (Msg/Sec)
-----------------------|---------------------------|--------------------|----------------------------------|----------------------------
CAN FD STANDARD FORMAT | 1                         | 5                  |  7430                            | 6578
CAN FD EXTENDED FORMAT | 1                         | 5                  |  6510                            | 5714

### IPC performance

#### IPC NOTIFY

- 10000 messages are sent and average one way message latency is measured

Local Core  | Remote Core | Average Message Latency (us)
------------|-------------|------------------------------
 r5f0-0	| r5f0-1	|  1.46

#### IPC RPMSG

- 10000 messages are sent and average one way message latency is measured

Local Core  | Remote Core | Message Size | Average Message Latency (us)
------------|-------------|--------------|------------------------------
 r5f0-0	| r5f0-1	| 4	| 9.781
 r5f0-0	| r5f0-1	| 32	| 11.794
 r5f0-0	| r5f0-1	| 64	| 13.971
 r5f0-0	| r5f0-1	| 112	| 17.326

### MCSPI performance

### MCSPI driver performance in different modes
- measurement is provided for Master mode in Loopback configuration with TX and RX.
- Transfer time captured with driver API in different operation mode.
- Throughput comparison is added for transfer of 400 Bytes with different word width and corresponding number of words.
- Time
- CPU                       : R5F
- Transfer Length           : 400 Bytes
- SPI Clock speed           : 50MHz

Number of Words | Word Width (Bits)     | Polled mode Throughput / Transfer time  | Interrupt mode (Mbps) Throughput / Transfer time | Dma mode (Mbps) Throughput / Transfer time
----------------|-----------------------|-------------------------------|-------------------------------|-------------------------------
 400		| 08			| 10.75 Mbps / 297.66 us 	| 24.12 Mbps / 132.64 us 	|  0.92 Mbps / 3464.16 us
 200		| 16			| 21.65 Mbps / 147.77 us 	| 30.34 Mbps / 105.46 us 	|  0.96 Mbps / 3339.85 us
 100		| 32			| 37.79 Mbps / 84.68 us 	| 35.33 Mbps / 90.58 us 	|  0.98 Mbps / 3278.02 us
- Theoretically for 400 Bytes at 50MHz time required for clocks is 64us.
- Additionally hardware adds 160ns + 1bit time delay between each word transfer as measured in the scope

### DPL Low latency interrupt performance

Interrupt handler                         |   Measured execution time (ns)
------------------------------------------|-------------------------------
Non Re-entrant, Without FPU context save  |	            310
Non Re-entrant, With FPU context save	  |             426
Re-entrant, Without FPU context save	  |             376
Re-entrant, With FPU context save	      |             496

### ARM R5F

### COREMARK

2K performance run parameters for coremark.
- CoreMark Size    : 666
- Begin tick       : 56
- End tick         : 8185916
- Total ticks      : 8185860
- Total time (secs): 8.185860
- Iterations/Sec   : 1832.428114
- Iterations       : 15000
- Memory location  : STACK
- seedcrc          : 0xe9f5
- [0]crclist       : 0xe714
- [0]crcmatrix     : 0x1fd7
- [0]crcstate      : 0x8e3a
- [0]crcfinal      : 0x65c5
CoreMark 1.0 : 1832.428114 
CoreMark/MHz :4.581070 / STACK

### DHRYSTONE

- BEGIN cycle count:                         7
- END Cycle count:                           146102829
- USER cycle count:                          146102822

BENCHMARK Using clock 500000000
- Usertime in sec:                           0.292206
- Microseconds for one run through Dhrystone:   0.6 
- Dhrystones per Second:                     1711123.8 

Normalized MIPS/MHz:                         1.9478

### DTHE

### AES CMAC

- Software/Application used : test_dthe_aes_cmac_stream_unaligned 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 500MHZ 
| Key Length | Size | Performance (Mbps) | 
|------------|------|--------------------| 
| 256 |  32.00 KB | 227.500655 |
| 256 |  16.00 KB | 227.995714 |
| 256 |  8.00 KB | 224.086877 |
| 256 |  4.00 KB | 210.908436 |
| 256 |  2.00 KB | 186.891155 |
| 256 |  1024.00 B | 153.012813 |
| 256 |  512.00 B | 111.869777 |
| 128 |  32.00 KB | 229.131231 |
| 128 |  16.00 KB | 228.822821 |
| 128 |  8.00 KB | 224.602962 |
| 128 |  4.00 KB | 211.332826 |
| 128 |  2.00 KB | 188.023595 |
| 128 |  1024.00 B | 151.692467 |
| 128 |  512.00 B | 112.918344 |

### AES ECB

- Software/Application used : test_dthe_aes_ecb 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 500MHZ 
| Key Length | operation  | Size | Performance (Mbps) | 
|-------------|------------|------|-------------| 
| 256 | Encryption |  32.00 KB | 115.285902 |
| 256 | Decryption |  32.00 KB | 114.974531 |
| 256 | Encryption |  16.00 KB | 114.847494 |
| 256 | Decryption |  16.00 KB | 114.562211 |
| 256 | Encryption |  8.00 KB | 115.275154 |
| 256 | Decryption |  8.00 KB | 115.558095 |
| 256 | Encryption |  4.00 KB | 116.513416 |
| 256 | Decryption |  4.00 KB | 116.981779 |
| 256 | Encryption |  2.00 KB | 113.932853 |
| 256 | Decryption |  2.00 KB | 115.315315 |
| 256 | Encryption |  1024.00 B | 109.732901 |
| 256 | Decryption |  1024.00 B | 110.006983 |
| 256 | Encryption |  512.00 B | 100.156495 |
| 256 | Decryption |  512.00 B | 100.107537 |
| 128 | Encryption |  32.00 KB | 124.705652 |
| 128 | Decryption |  32.00 KB | 124.864606 |
| 128 | Encryption |  16.00 KB | 124.841652 |
| 128 | Decryption |  16.00 KB | 124.526631 |
| 128 | Encryption |  8.00 KB | 124.186598 |
| 128 | Decryption |  8.00 KB | 125.296819 |
| 128 | Encryption |  4.00 KB | 126.145270 |
| 128 | Decryption |  4.00 KB | 127.616155 |
| 128 | Encryption |  2.00 KB | 124.347298 |
| 128 | Decryption |  2.00 KB | 124.843793 |
| 128 | Encryption |  1024.00 B | 117.823035 |
| 128 | Decryption |  1024.00 B | 119.118246 |
| 128 | Encryption |  512.00 B | 106.070023 |
| 128 | Decryption |  512.00 B | 107.948556 |

### AES ECB STREAM

- Software/Application used : test_dthe_aes_ecb_stream 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 500MHZ 
| Key Length | operation  | Size | Stream Size | Performance (Mbps) | 
|------------|------------|------|-------------|--------------------| 
| 256 | Encryption |  512.00 B | 256 | 78.227655 |
| 256 | Decryption |  512.00 B | 256 | 83.862250 |
| 256 | Encryption |  1024.00 B | 256 | 92.036671 |
| 256 | Decryption |  1024.00 B | 256 | 93.607880 |
| 256 | Encryption |  1024.00 B | 512 | 100.446319 |
| 256 | Decryption |  1024.00 B | 512 | 100.468493 |
| 256 | Encryption |  2.00 KB | 256 | 96.311885 |
| 256 | Decryption |  2.00 KB | 256 | 97.655179 |
| 256 | Encryption |  2.00 KB | 512 | 105.340311 |
| 256 | Decryption |  2.00 KB | 512 | 105.169913 |
| 256 | Encryption |  2.00 KB | 1024 | 109.587575 |
| 256 | Decryption |  2.00 KB | 1024 | 109.555333 |
| 256 | Encryption |  4.00 KB | 256 | 98.817257 |
| 256 | Decryption |  4.00 KB | 256 | 99.701820 |
| 256 | Encryption |  4.00 KB | 512 | 108.308929 |
| 256 | Decryption |  4.00 KB | 512 | 107.907320 |
| 256 | Encryption |  4.00 KB | 1024 | 112.717916 |
| 256 | Decryption |  4.00 KB | 1024 | 112.631130 |
| 256 | Encryption |  4.00 KB | 2048 | 114.526175 |
| 256 | Decryption |  4.00 KB | 2048 | 114.917375 |
| 256 | Encryption |  8.00 KB | 256 | 98.360459 |
| 256 | Decryption |  8.00 KB | 256 | 98.617406 |
| 256 | Encryption |  8.00 KB | 512 | 106.511338 |
| 256 | Decryption |  8.00 KB | 512 | 106.739286 |
| 256 | Encryption |  8.00 KB | 1024 | 110.884388 |
| 256 | Decryption |  8.00 KB | 1024 | 110.936193 |
| 256 | Encryption |  8.00 KB | 2048 | 113.370353 |
| 256 | Decryption |  8.00 KB | 2048 | 113.014927 |
| 256 | Encryption |  8.00 KB | 4096 | 114.134845 |
| 256 | Decryption |  8.00 KB | 4096 | 114.350323 |
| 256 | Encryption |  16.00 KB | 256 | 98.427379 |
| 256 | Decryption |  16.00 KB | 256 | 98.474262 |
| 256 | Encryption |  16.00 KB | 512 | 106.153522 |
| 256 | Decryption |  16.00 KB | 512 | 105.785465 |
| 256 | Encryption |  16.00 KB | 1024 | 110.358949 |
| 256 | Decryption |  16.00 KB | 1024 | 109.928376 |
| 256 | Encryption |  16.00 KB | 2048 | 112.475715 |
| 256 | Decryption |  16.00 KB | 2048 | 112.083296 |
| 256 | Encryption |  16.00 KB | 4096 | 113.531202 |
| 256 | Decryption |  16.00 KB | 4096 | 113.309981 |
| 256 | Encryption |  16.00 KB | 8192 | 114.147966 |
| 256 | Decryption |  16.00 KB | 8192 | 113.880191 |
| 256 | Encryption |  32.00 KB | 256 | 98.696863 |
| 256 | Decryption |  32.00 KB | 256 | 98.901513 |
| 256 | Encryption |  32.00 KB | 512 | 106.307809 |
| 256 | Decryption |  32.00 KB | 512 | 106.277984 |
| 256 | Encryption |  32.00 KB | 1024 | 110.564684 |
| 256 | Decryption |  32.00 KB | 1024 | 110.326252 |
| 256 | Encryption |  32.00 KB | 2048 | 112.705219 |
| 256 | Decryption |  32.00 KB | 2048 | 112.551436 |
| 256 | Encryption |  32.00 KB | 4096 | 113.814234 |
| 256 | Decryption |  32.00 KB | 4096 | 113.818681 |
| 256 | Encryption |  32.00 KB | 8192 | 114.400326 |
| 256 | Decryption |  32.00 KB | 8192 | 114.366886 |
| 256 | Encryption |  32.00 KB | 16384 | 114.738514 |
| 256 | Decryption |  32.00 KB | 16384 | 114.616708 |
| 128 | Encryption |  512.00 B | 256 | 84.649087 |
| 128 | Decryption |  512.00 B | 256 | 88.010314 |
| 128 | Encryption |  1024.00 B | 256 | 97.477392 |
| 128 | Decryption |  1024.00 B | 256 | 98.558676 |
| 128 | Encryption |  1024.00 B | 512 | 107.343152 |
| 128 | Decryption |  1024.00 B | 512 | 107.166218 |
| 128 | Encryption |  2.00 KB | 256 | 103.511454 |
| 128 | Decryption |  2.00 KB | 256 | 104.973154 |
| 128 | Encryption |  2.00 KB | 512 | 113.785680 |
| 128 | Decryption |  2.00 KB | 512 | 113.498760 |
| 128 | Encryption |  2.00 KB | 1024 | 118.561401 |
| 128 | Decryption |  2.00 KB | 1024 | 117.100505 |
| 128 | Encryption |  4.00 KB | 256 | 106.454589 |
| 128 | Decryption |  4.00 KB | 256 | 107.645003 |
| 128 | Encryption |  4.00 KB | 512 | 116.495190 |
| 128 | Decryption |  4.00 KB | 512 | 116.923340 |
| 128 | Encryption |  4.00 KB | 1024 | 122.095536 |
| 128 | Decryption |  4.00 KB | 1024 | 122.009160 |
| 128 | Encryption |  4.00 KB | 2048 | 124.319936 |
| 128 | Decryption |  4.00 KB | 2048 | 124.635807 |
| 128 | Encryption |  8.00 KB | 256 | 105.703908 |
| 128 | Decryption |  8.00 KB | 256 | 105.806302 |
| 128 | Encryption |  8.00 KB | 512 | 114.760012 |
| 128 | Decryption |  8.00 KB | 512 | 115.102253 |
| 128 | Encryption |  8.00 KB | 1024 | 119.842297 |
| 128 | Decryption |  8.00 KB | 1024 | 120.101453 |
| 128 | Encryption |  8.00 KB | 2048 | 122.750498 |
| 128 | Decryption |  8.00 KB | 2048 | 122.499028 |
| 128 | Encryption |  8.00 KB | 4096 | 124.207781 |
| 128 | Decryption |  8.00 KB | 4096 | 123.815426 |
| 128 | Encryption |  16.00 KB | 256 | 105.556128 |
| 128 | Decryption |  16.00 KB | 256 | 105.750984 |
| 128 | Encryption |  16.00 KB | 512 | 114.426992 |
| 128 | Decryption |  16.00 KB | 512 | 114.196896 |
| 128 | Encryption |  16.00 KB | 1024 | 119.356448 |
| 128 | Decryption |  16.00 KB | 1024 | 118.817195 |
| 128 | Encryption |  16.00 KB | 2048 | 121.668938 |
| 128 | Decryption |  16.00 KB | 2048 | 121.523194 |
| 128 | Encryption |  16.00 KB | 4096 | 123.214373 |
| 128 | Decryption |  16.00 KB | 4096 | 122.977613 |
| 128 | Encryption |  16.00 KB | 8192 | 123.765387 |
| 128 | Decryption |  16.00 KB | 8192 | 123.571926 |
| 128 | Encryption |  32.00 KB | 256 | 105.731023 |
| 128 | Decryption |  32.00 KB | 256 | 106.060067 |
| 128 | Encryption |  32.00 KB | 512 | 114.692932 |
| 128 | Decryption |  32.00 KB | 512 | 114.632747 |
| 128 | Encryption |  32.00 KB | 1024 | 119.586549 |
| 128 | Decryption |  32.00 KB | 1024 | 119.431490 |
| 128 | Encryption |  32.00 KB | 2048 | 122.125569 |
| 128 | Decryption |  32.00 KB | 2048 | 121.881637 |
| 128 | Encryption |  32.00 KB | 4096 | 123.517660 |
| 128 | Decryption |  32.00 KB | 4096 | 123.262113 |
| 128 | Encryption |  32.00 KB | 8192 | 124.096534 |
| 128 | Decryption |  32.00 KB | 8192 | 124.077033 |
| 128 | Encryption |  32.00 KB | 16384 | 124.535387 |
| 128 | Decryption |  32.00 KB | 16384 | 124.368300 |

### AES CBC

- Software/Application used : test_dthe_aes_cbc 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 500MHZ 
| Key Length | operation  | Size | Performance (Mbps) | 
|-------------|------------|------|-------------| 
| 256 | Encryption |  32.00 KB | 114.883330 |
| 256 | Decryption |  32.00 KB | 115.013978 |
| 256 | Encryption |  16.00 KB | 115.246571 |
| 256 | Decryption |  16.00 KB | 114.961321 |
| 256 | Encryption |  8.00 KB | 115.762624 |
| 256 | Decryption |  8.00 KB | 115.216382 |
| 256 | Encryption |  4.00 KB | 115.442881 |
| 256 | Decryption |  4.00 KB | 116.757527 |
| 256 | Encryption |  2.00 KB | 114.370279 |
| 256 | Decryption |  2.00 KB | 114.674468 |
| 256 | Encryption |  1024.00 B | 108.491815 |
| 256 | Decryption |  1024.00 B | 108.939068 |
| 256 | Encryption |  512.00 B | 98.442607 |
| 256 | Decryption |  512.00 B | 98.656005 |
| 128 | Encryption |  32.00 KB | 124.958529 |
| 128 | Decryption |  32.00 KB | 124.833567 |
| 128 | Encryption |  16.00 KB | 124.158130 |
| 128 | Decryption |  16.00 KB | 124.475307 |
| 128 | Encryption |  8.00 KB | 124.518823 |
| 128 | Decryption |  8.00 KB | 123.720059 |
| 128 | Encryption |  4.00 KB | 126.020106 |
| 128 | Decryption |  4.00 KB | 127.421625 |
| 128 | Encryption |  2.00 KB | 123.269532 |
| 128 | Decryption |  2.00 KB | 124.326539 |
| 128 | Encryption |  1024.00 B | 117.189288 |
| 128 | Decryption |  1024.00 B | 117.667337 |
| 128 | Encryption |  512.00 B | 103.361260 |
| 128 | Decryption |  512.00 B | 105.976714 |

### AES CBC STREAM

- Software/Application used : test_dthe_aes_cbc_stream 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 500MHZ 
| Key Length | operation  | Size | Stream Size | Performance (Mbps) | 
|------------|------------|------|-------------|--------------------| 
| 256 | Encryption |  512.00 B | 256 | 77.882568 |
| 256 | Decryption |  512.00 B | 256 | 83.913792 |
| 256 | Encryption |  1024.00 B | 256 | 92.454236 |
| 256 | Decryption |  1024.00 B | 256 | 92.905099 |
| 256 | Encryption |  1024.00 B | 512 | 99.698179 |
| 256 | Decryption |  1024.00 B | 512 | 99.766173 |
| 256 | Encryption |  2.00 KB | 256 | 97.044364 |
| 256 | Decryption |  2.00 KB | 256 | 98.733292 |
| 256 | Encryption |  2.00 KB | 512 | 105.671865 |
| 256 | Decryption |  2.00 KB | 512 | 105.534371 |
| 256 | Encryption |  2.00 KB | 1024 | 109.555333 |
| 256 | Decryption |  2.00 KB | 1024 | 109.419245 |
| 256 | Encryption |  4.00 KB | 256 | 99.877470 |
| 256 | Decryption |  4.00 KB | 256 | 101.003002 |
| 256 | Encryption |  4.00 KB | 512 | 108.608323 |
| 256 | Decryption |  4.00 KB | 512 | 108.295327 |
| 256 | Encryption |  4.00 KB | 1024 | 112.799400 |
| 256 | Decryption |  4.00 KB | 1024 | 112.801729 |
| 256 | Encryption |  4.00 KB | 2048 | 114.675271 |
| 256 | Decryption |  4.00 KB | 2048 | 114.773277 |
| 256 | Encryption |  8.00 KB | 256 | 99.699999 |
| 256 | Decryption |  8.00 KB | 256 | 99.902439 |
| 256 | Encryption |  8.00 KB | 512 | 107.488224 |
| 256 | Decryption |  8.00 KB | 512 | 107.047536 |
| 256 | Encryption |  8.00 KB | 1024 | 110.852503 |
| 256 | Decryption |  8.00 KB | 1024 | 111.057637 |
| 256 | Encryption |  8.00 KB | 2048 | 113.284910 |
| 256 | Decryption |  8.00 KB | 2048 | 113.076546 |
| 256 | Encryption |  8.00 KB | 4096 | 114.339550 |
| 256 | Decryption |  8.00 KB | 4096 | 114.210827 |
| 256 | Encryption |  16.00 KB | 256 | 99.672706 |
| 256 | Decryption |  16.00 KB | 256 | 99.560201 |
| 256 | Encryption |  16.00 KB | 512 | 106.692020 |
| 256 | Decryption |  16.00 KB | 512 | 106.540601 |
| 256 | Encryption |  16.00 KB | 1024 | 110.561326 |
| 256 | Decryption |  16.00 KB | 1024 | 110.140650 |
| 256 | Encryption |  16.00 KB | 2048 | 112.522256 |
| 256 | Decryption |  16.00 KB | 2048 | 112.392193 |
| 256 | Encryption |  16.00 KB | 4096 | 113.619775 |
| 256 | Decryption |  16.00 KB | 4096 | 113.226780 |
| 256 | Encryption |  16.00 KB | 8192 | 114.151346 |
| 256 | Decryption |  16.00 KB | 8192 | 113.969904 |
| 256 | Encryption |  32.00 KB | 256 | 99.786377 |
| 256 | Decryption |  32.00 KB | 256 | 99.842245 |
| 256 | Encryption |  32.00 KB | 512 | 106.960966 |
| 256 | Decryption |  32.00 KB | 512 | 106.845525 |
| 256 | Encryption |  32.00 KB | 1024 | 110.745542 |
| 256 | Decryption |  32.00 KB | 1024 | 110.750501 |
| 256 | Encryption |  32.00 KB | 2048 | 112.775233 |
| 256 | Decryption |  32.00 KB | 2048 | 112.710453 |
| 256 | Encryption |  32.00 KB | 4096 | 113.907110 |
| 256 | Decryption |  32.00 KB | 4096 | 113.707993 |
| 256 | Encryption |  32.00 KB | 8192 | 114.523773 |
| 256 | Decryption |  32.00 KB | 8192 | 114.170139 |
| 256 | Encryption |  32.00 KB | 16384 | 114.673465 |
| 256 | Decryption |  32.00 KB | 16384 | 114.707285 |
| 128 | Encryption |  512.00 B | 256 | 84.915831 |
| 128 | Decryption |  512.00 B | 256 | 88.086022 |
| 128 | Encryption |  1024.00 B | 256 | 97.833616 |
| 128 | Decryption |  1024.00 B | 256 | 99.618163 |
| 128 | Encryption |  1024.00 B | 512 | 107.247591 |
| 128 | Decryption |  1024.00 B | 512 | 107.197069 |
| 128 | Encryption |  2.00 KB | 256 | 103.881611 |
| 128 | Decryption |  2.00 KB | 256 | 105.919164 |
| 128 | Encryption |  2.00 KB | 512 | 113.986753 |
| 128 | Decryption |  2.00 KB | 512 | 114.059759 |
| 128 | Encryption |  2.00 KB | 1024 | 118.477381 |
| 128 | Decryption |  2.00 KB | 1024 | 118.480808 |
| 128 | Encryption |  4.00 KB | 256 | 108.410695 |
| 128 | Decryption |  4.00 KB | 256 | 108.961527 |
| 128 | Encryption |  4.00 KB | 512 | 117.631010 |
| 128 | Decryption |  4.00 KB | 512 | 117.169174 |
| 128 | Encryption |  4.00 KB | 1024 | 122.068246 |
| 128 | Decryption |  4.00 KB | 1024 | 122.237641 |
| 128 | Encryption |  4.00 KB | 2048 | 124.854258 |
| 128 | Decryption |  4.00 KB | 2048 | 124.388837 |
| 128 | Encryption |  8.00 KB | 256 | 106.973100 |
| 128 | Decryption |  8.00 KB | 256 | 107.177084 |
| 128 | Encryption |  8.00 KB | 512 | 115.762624 |
| 128 | Decryption |  8.00 KB | 512 | 115.493742 |
| 128 | Encryption |  8.00 KB | 1024 | 120.125228 |
| 128 | Decryption |  8.00 KB | 1024 | 120.011280 |
| 128 | Encryption |  8.00 KB | 2048 | 122.518723 |
| 128 | Decryption |  8.00 KB | 2048 | 122.707749 |
| 128 | Encryption |  8.00 KB | 4096 | 124.154602 |
| 128 | Decryption |  8.00 KB | 4096 | 124.051198 |
| 128 | Encryption |  16.00 KB | 256 | 106.768500 |
| 128 | Decryption |  16.00 KB | 256 | 106.751630 |
| 128 | Encryption |  16.00 KB | 512 | 115.177100 |
| 128 | Decryption |  16.00 KB | 512 | 114.830993 |
| 128 | Encryption |  16.00 KB | 1024 | 119.494642 |
| 128 | Decryption |  16.00 KB | 1024 | 119.271081 |
| 128 | Encryption |  16.00 KB | 2048 | 121.981681 |
| 128 | Decryption |  16.00 KB | 2048 | 121.832469 |
| 128 | Encryption |  16.00 KB | 4096 | 123.141907 |
| 128 | Decryption |  16.00 KB | 4096 | 122.894363 |
| 128 | Encryption |  16.00 KB | 8192 | 123.826655 |
| 128 | Decryption |  16.00 KB | 8192 | 123.568198 |
| 128 | Encryption |  32.00 KB | 256 | 107.063275 |
| 128 | Decryption |  32.00 KB | 256 | 107.237676 |
| 128 | Encryption |  32.00 KB | 512 | 115.370227 |
| 128 | Decryption |  32.00 KB | 512 | 115.283975 |
| 128 | Encryption |  32.00 KB | 1024 | 119.847996 |
| 128 | Decryption |  32.00 KB | 1024 | 119.864545 |
| 128 | Encryption |  32.00 KB | 2048 | 122.285768 |
| 128 | Decryption |  32.00 KB | 2048 | 122.155503 |
| 128 | Encryption |  32.00 KB | 4096 | 123.485310 |
| 128 | Decryption |  32.00 KB | 4096 | 123.427052 |
| 128 | Encryption |  32.00 KB | 8192 | 124.156249 |
| 128 | Decryption |  32.00 KB | 8192 | 123.935895 |
| 128 | Encryption |  32.00 KB | 16384 | 124.461950 |
| 128 | Decryption |  32.00 KB | 16384 | 124.422961 |

### SHA

- Software/Application used : test_dthe_sha 
- Code Placement            : OCMC 
- Data Placement            : OCMC 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 500MHZ 
| SHA | Size | Performance (Mbps) | 
|-----|------|-------------| 
| 512 |  32.00 KB | 371.775344 |
| 512 |  16.00 KB | 370.247336 |
| 512 |  8.00 KB | 365.669393 |
| 512 |  4.00 KB | 357.596525 |
| 512 |  2.00 KB | 341.447149 |
| 512 |  1024.00 B | 313.773556 |
| 512 |  512.00 B | 268.273513 |
| 256 |  32.00 KB | 359.082678 |
| 256 |  16.00 KB | 357.830825 |
| 256 |  8.00 KB | 352.882896 |
| 256 |  4.00 KB | 347.863012 |
| 256 |  2.00 KB | 336.040692 |
| 256 |  1024.00 B | 313.437404 |
| 256 |  512.00 B | 276.756757 |
| 384 |  32.00 KB | 372.263168 |
| 384 |  16.00 KB | 370.318468 |
| 384 |  8.00 KB | 366.053375 |
| 384 |  4.00 KB | 357.378122 |
| 384 |  2.00 KB | 341.689260 |
| 384 |  1024.00 B | 313.293560 |
| 384 |  512.00 B | 267.642446 |
| 224 |  32.00 KB | 372.309694 |
| 224 |  16.00 KB | 370.427312 |
| 224 |  8.00 KB | 363.943312 |
| 224 |  4.00 KB | 357.799568 |
| 224 |  2.00 KB | 342.331801 |
| 224 |  1024.00 B | 314.834743 |
| 224 |  512.00 B | 269.828722 |
| 1 |  32.00 KB | 372.824371 |
| 1 |  16.00 KB | 369.256427 |
| 1 |  8.00 KB | 366.008400 |
| 1 |  4.00 KB | 357.604330 |
| 1 |  2.00 KB | 341.447149 |
| 1 |  1024.00 B | 313.293560 |
| 1 |  512.00 B | 267.642446 |


### AES CTR STREAM

- Software/Application used : test_dthe_aes_ctr_stream 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 500MHZ 
| Key Length | operation  | Size | Stream Size | Performance (Mbps) | 
|------------|------------|------|-------------|--------------------| 
| 256 | Encryption |  512.00 B | 256 | 76.876877 |
| 256 | Decryption |  512.00 B | 256 | 83.279115 |
| 256 | Encryption |  1024.00 B | 256 | 92.248097 |
| 256 | Decryption |  1024.00 B | 256 | 93.447709 |
| 256 | Encryption |  1024.00 B | 512 | 98.677395 |
| 256 | Decryption |  1024.00 B | 512 | 99.581834 |
| 256 | Encryption |  2.00 KB | 256 | 97.080015 |
| 256 | Decryption |  2.00 KB | 256 | 97.695940 |
| 256 | Encryption |  2.00 KB | 512 | 105.471868 |
| 256 | Decryption |  2.00 KB | 512 | 105.605115 |
| 256 | Encryption |  2.00 KB | 1024 | 109.464570 |
| 256 | Decryption |  2.00 KB | 1024 | 109.457257 |
| 256 | Encryption |  4.00 KB | 256 | 100.132010 |
| 256 | Decryption |  4.00 KB | 256 | 100.921500 |
| 256 | Encryption |  4.00 KB | 512 | 108.712096 |
| 256 | Decryption |  4.00 KB | 512 | 108.684692 |
| 256 | Encryption |  4.00 KB | 1024 | 112.459502 |
| 256 | Decryption |  4.00 KB | 1024 | 112.689231 |
| 256 | Encryption |  4.00 KB | 2048 | 114.936723 |
| 256 | Decryption |  4.00 KB | 2048 | 114.618312 |
| 256 | Encryption |  8.00 KB | 256 | 99.803244 |
| 256 | Decryption |  8.00 KB | 256 | 100.375551 |
| 256 | Encryption |  8.00 KB | 512 | 107.312920 |
| 256 | Decryption |  8.00 KB | 512 | 106.857284 |
| 256 | Encryption |  8.00 KB | 1024 | 111.228030 |
| 256 | Decryption |  8.00 KB | 1024 | 111.174443 |
| 256 | Encryption |  8.00 KB | 2048 | 113.126515 |
| 256 | Decryption |  8.00 KB | 2048 | 113.164802 |
| 256 | Encryption |  8.00 KB | 4096 | 114.435784 |
| 256 | Decryption |  8.00 KB | 4096 | 114.220382 |
| 256 | Encryption |  16.00 KB | 256 | 99.467270 |
| 256 | Decryption |  16.00 KB | 256 | 99.648154 |
| 256 | Encryption |  16.00 KB | 512 | 106.729203 |
| 256 | Decryption |  16.00 KB | 512 | 106.445252 |
| 256 | Encryption |  16.00 KB | 1024 | 110.578302 |
| 256 | Decryption |  16.00 KB | 1024 | 110.340740 |
| 256 | Encryption |  16.00 KB | 2048 | 112.559555 |
| 256 | Decryption |  16.00 KB | 2048 | 112.264930 |
| 256 | Encryption |  16.00 KB | 4096 | 113.637704 |
| 256 | Decryption |  16.00 KB | 4096 | 113.243802 |
| 256 | Encryption |  16.00 KB | 8192 | 114.177797 |
| 256 | Decryption |  16.00 KB | 8192 | 113.929684 |
| 256 | Encryption |  32.00 KB | 256 | 99.805524 |
| 256 | Decryption |  32.00 KB | 256 | 99.837605 |
| 256 | Encryption |  32.00 KB | 512 | 106.997726 |
| 256 | Decryption |  32.00 KB | 512 | 106.842999 |
| 256 | Encryption |  32.00 KB | 1024 | 110.896209 |
| 256 | Decryption |  32.00 KB | 1024 | 110.632249 |
| 256 | Encryption |  32.00 KB | 2048 | 112.899086 |
| 256 | Decryption |  32.00 KB | 2048 | 112.656494 |
| 256 | Encryption |  32.00 KB | 4096 | 113.940974 |
| 256 | Decryption |  32.00 KB | 4096 | 113.724864 |
| 256 | Encryption |  32.00 KB | 8192 | 114.437382 |
| 256 | Decryption |  32.00 KB | 8192 | 114.413008 |
| 256 | Encryption |  32.00 KB | 16384 | 114.712405 |
| 256 | Decryption |  32.00 KB | 16384 | 114.638362 |
| 128 | Encryption |  512.00 B | 256 | 84.859534 |
| 128 | Decryption |  512.00 B | 256 | 88.169451 |
| 128 | Encryption |  1024.00 B | 256 | 98.575279 |
| 128 | Decryption |  1024.00 B | 256 | 99.374060 |
| 128 | Encryption |  1024.00 B | 512 | 107.076569 |
| 128 | Decryption |  1024.00 B | 512 | 107.185848 |
| 128 | Encryption |  2.00 KB | 256 | 105.420291 |
| 128 | Decryption |  2.00 KB | 256 | 105.897257 |
| 128 | Encryption |  2.00 KB | 512 | 113.909090 |
| 128 | Decryption |  2.00 KB | 512 | 113.977238 |
| 128 | Encryption |  2.00 KB | 1024 | 117.884073 |
| 128 | Decryption |  2.00 KB | 1024 | 118.343879 |
| 128 | Encryption |  4.00 KB | 256 | 108.476013 |
| 128 | Decryption |  4.00 KB | 256 | 108.953556 |
| 128 | Encryption |  4.00 KB | 512 | 116.681860 |
| 128 | Decryption |  4.00 KB | 512 | 117.333639 |
| 128 | Encryption |  4.00 KB | 1024 | 122.151974 |
| 128 | Decryption |  4.00 KB | 1024 | 121.797826 |
| 128 | Encryption |  4.00 KB | 2048 | 124.758235 |
| 128 | Decryption |  4.00 KB | 2048 | 124.756335 |
| 128 | Encryption |  8.00 KB | 256 | 107.166218 |
| 128 | Decryption |  8.00 KB | 256 | 107.389589 |
| 128 | Encryption |  8.00 KB | 512 | 115.748721 |
| 128 | Decryption |  8.00 KB | 512 | 115.973626 |
| 128 | Encryption |  8.00 KB | 1024 | 120.376765 |
| 128 | Decryption |  8.00 KB | 1024 | 120.082087 |
| 128 | Encryption |  8.00 KB | 2048 | 122.907040 |
| 128 | Decryption |  8.00 KB | 2048 | 122.557673 |
| 128 | Encryption |  8.00 KB | 4096 | 124.051668 |
| 128 | Decryption |  8.00 KB | 4096 | 123.579149 |
| 128 | Encryption |  16.00 KB | 256 | 106.655557 |
| 128 | Decryption |  16.00 KB | 256 | 106.810959 |
| 128 | Encryption |  16.00 KB | 512 | 115.075170 |
| 128 | Decryption |  16.00 KB | 512 | 114.914151 |
| 128 | Encryption |  16.00 KB | 1024 | 119.566804 |
| 128 | Decryption |  16.00 KB | 1024 | 119.323416 |
| 128 | Encryption |  16.00 KB | 2048 | 122.030515 |
| 128 | Decryption |  16.00 KB | 2048 | 121.724078 |
| 128 | Encryption |  16.00 KB | 4096 | 123.205107 |
| 128 | Decryption |  16.00 KB | 4096 | 122.854508 |
| 128 | Encryption |  16.00 KB | 8192 | 123.859418 |
| 128 | Decryption |  16.00 KB | 8192 | 123.558646 |
| 128 | Encryption |  32.00 KB | 256 | 106.964370 |
| 128 | Decryption |  32.00 KB | 256 | 107.057678 |
| 128 | Encryption |  32.00 KB | 512 | 115.376625 |
| 128 | Decryption |  32.00 KB | 512 | 115.195523 |
| 128 | Encryption |  32.00 KB | 1024 | 119.862682 |
| 128 | Decryption |  32.00 KB | 1024 | 119.762580 |
| 128 | Encryption |  32.00 KB | 2048 | 122.291929 |
| 128 | Decryption |  32.00 KB | 2048 | 122.182718 |
| 128 | Encryption |  32.00 KB | 4096 | 123.541177 |
| 128 | Decryption |  32.00 KB | 4096 | 123.515099 |
| 128 | Encryption |  32.00 KB | 8192 | 124.181892 |
| 128 | Decryption |  32.00 KB | 8192 | 124.176951 |
| 128 | Encryption |  32.00 KB | 16384 | 124.502974 |
| 128 | Decryption |  32.00 KB | 16384 | 124.405129 |

### AES CTR

- Software/Application used : test_dthe_aes_ctr 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 500MHZ 
| Key Length | operation  | Size | Performance (Mbps) | 
|-------------|------------|------|-------------| 
| 256 | Encryption |  32.00 KB | 115.074968 |
| 256 | Decryption |  32.00 KB | 114.915058 |
| 256 | Encryption |  16.00 KB | 114.780915 |
| 256 | Decryption |  16.00 KB | 114.645381 |
| 256 | Encryption |  8.00 KB | 114.966967 |
| 256 | Decryption |  8.00 KB | 114.781317 |
| 256 | Encryption |  4.00 KB | 116.259597 |
| 256 | Decryption |  4.00 KB | 117.349606 |
| 256 | Encryption |  2.00 KB | 113.321345 |
| 256 | Decryption |  2.00 KB | 114.442178 |
| 256 | Encryption |  1024.00 B | 108.245243 |
| 256 | Decryption |  1024.00 B | 109.043474 |
| 256 | Encryption |  512.00 B | 96.105115 |
| 256 | Decryption |  512.00 B | 98.679773 |
| 128 | Encryption |  32.00 KB | 124.661412 |
| 128 | Decryption |  32.00 KB | 124.989868 |
| 128 | Encryption |  16.00 KB | 124.146135 |
| 128 | Decryption |  16.00 KB | 124.428749 |
| 128 | Encryption |  8.00 KB | 125.606124 |
| 128 | Decryption |  8.00 KB | 125.318382 |
| 128 | Encryption |  4.00 KB | 125.540197 |
| 128 | Decryption |  4.00 KB | 127.219785 |
| 128 | Encryption |  2.00 KB | 123.778009 |
| 128 | Decryption |  2.00 KB | 123.764919 |
| 128 | Encryption |  1024.00 B | 117.407630 |
| 128 | Decryption |  1024.00 B | 117.945174 |
| 128 | Encryption |  512.00 B | 105.621454 |
| 128 | Decryption |  512.00 B | 106.444906 |

### HMAC SHA

- Software/Application used : test_dthe_hmac_sha 
- Code Placement            : OCMC 
- Data Placement            : OCMC 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 500MHZ 
| SHA | Size | Performance (Mbps) | 
|-----|------|-------------| 
| 512 |  32.00 KB | 368.899959 |
| 512 |  16.00 KB | 364.613527 |
| 512 |  8.00 KB | 353.831701 |
| 512 |  4.00 KB | 338.044443 |
| 512 |  2.00 KB | 308.120510 |
| 512 |  1024.00 B | 261.207831 |
| 512 |  512.00 B | 200.234650 |
| 256 |  32.00 KB | 357.734139 |
| 256 |  16.00 KB | 353.986507 |
| 256 |  8.00 KB | 347.383598 |
| 256 |  4.00 KB | 334.299123 |
| 256 |  2.00 KB | 310.561832 |
| 256 |  1024.00 B | 272.848388 |
| 256 |  512.00 B | 219.459923 |

### AES CMAC

- Software/Application used : test_athe_aes_cmac 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 500MHZ 
| Key Length | Size | Performance (Mbps) | 
|------------|------|--------------------| 
| 256 |  32.00 KB | 296.317731 |
| 256 |  16.00 KB | 298.799531 |
| 256 |  8.00 KB | 292.388686 |
| 256 |  4.00 KB | 270.202520 |
| 256 |  2.00 KB | 231.844682 |
| 256 |  1024.00 B | 181.673024 |
| 256 |  512.00 B | 126.139443 |
| 128 |  32.00 KB | 299.314695 |
| 128 |  16.00 KB | 293.258754 |
| 128 |  8.00 KB | 291.449867 |
| 128 |  4.00 KB | 270.756214 |
| 128 |  2.00 KB | 232.872818 |
| 128 |  1024.00 B | 182.514927 |
| 128 |  512.00 B | 127.126009 |

### AES CMAC STREAM

- Software/Application used : test_dthe_aes_cmac_stream 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 500MHZ 
| Key Length | Input Data Size   | Stream Size        | Performance (Mbps) | 
|------------|-------------------|--------------------|--------------------| 
| 256        |      32.00 KB     |        512        |      228.287582      |
| 256        |      32.00 KB     |        1024        |      258.905609      |
| 256        |      32.00 KB     |        2048        |      277.368185      |
| 256        |      32.00 KB     |        4096        |      289.243833      |
| 256        |      32.00 KB     |        8192        |      293.374279      |
| 256        |      32.00 KB     |        16384        |      296.624860      |
| 256        |      16.00 KB     |        512        |      225.189502      |
| 256        |      16.00 KB     |        1024        |      256.922311      |
| 256        |      16.00 KB     |        2048        |      280.790752      |
| 256        |      16.00 KB     |        4096        |      291.772961      |
| 256        |      16.00 KB     |        8192        |      297.466343      |
| 256        |      8.00 KB     |        512        |      223.823608      |
| 256        |      8.00 KB     |        1024        |      255.572714      |
| 256        |      8.00 KB     |        2048        |      274.227563      |
| 256        |      8.00 KB     |        4096        |      284.219930      |
| 256        |      4.00 KB     |        512        |      210.797180      |
| 256        |      4.00 KB     |        1024        |      238.032282      |
| 256        |      4.00 KB     |        2048        |      252.481045      |
| 256        |      2.00 KB     |        512        |      186.788882      |
| 256        |      2.00 KB     |        1024        |      208.575211      |
| 256        |      1024.00 B     |        512        |      152.052862      |
| 128        |      32.00 KB     |        512        |      228.965922      |
| 128        |      32.00 KB     |        1024        |      259.084215      |
| 128        |      32.00 KB     |        2048        |      277.062134      |
| 128        |      32.00 KB     |        4096        |      288.269267      |
| 128        |      32.00 KB     |        8192        |      293.773408      |
| 128        |      32.00 KB     |        16384        |      295.541355      |
| 128        |      16.00 KB     |        512        |      227.651991      |
| 128        |      16.00 KB     |        1024        |      259.880957      |
| 128        |      16.00 KB     |        2048        |      282.469366      |
| 128        |      16.00 KB     |        4096        |      293.004395      |
| 128        |      16.00 KB     |        8192        |      298.730069      |
| 128        |      8.00 KB     |        512        |      223.805263      |
| 128        |      8.00 KB     |        1024        |      255.536839      |
| 128        |      8.00 KB     |        2048        |      274.650484      |
| 128        |      8.00 KB     |        4096        |      284.703940      |
| 128        |      4.00 KB     |        512        |      211.398268      |
| 128        |      4.00 KB     |        1024        |      238.309261      |
| 128        |      4.00 KB     |        2048        |      254.821451      |
| 128        |      2.00 KB     |        512        |      187.224317      |
| 128        |      2.00 KB     |        1024        |      209.401600      |
| 128        |      1024.00 B     |        512        |      150.284351      |

### EDMA

### EDMA MEMORY COPY BENCHMARK

EDMA Memory Copy Benchmark Numbers
Size in Bytes | Source Memory | Destination Memory | Transfer time(us)
--------------|---------------|--------------------|------------------
    1024      |      OCRAM    |     OCRAM          |    38   
    1024      |      TCMA     |     TCMA           |    37   
    1024      |      TCMB     |     TCMB           |    37   
    1024      |      OCRAM    |     TCMA           |    37   
    1024      |      TCMA     |     OCRAM          |    35   

### MATHLIB

### MATHLIB BENCHMARK

- Calculated for the 500 samples taken between 0 and 2 * Pi 
- Trignometric function timings compared between the optimized Mathlib mcusdk implementation and the compiler mathlib version
- The max error for each operation between the optimized Mathlib mcusdk functions and the compiler mathlib version is printed 

Function	| Err		| Max Cycles Mathlib (mcusdk) 	| avg cycles Mathlib (mcusdk) 	| max cycles mathlib (clang) 	| avg cycles mathlib (clang) 	|
----------------|---------------|-----------------------|-----------------------|-----------------------|-----------------------|
sin 		|0.0000007150	| 52			| 52.043999 		| 504			| 276.398010		|
cos  		|0.0000002870	| 65			| 65.125999 		| 504			| 277.592010		|
sincos sin  	|0.0000001790	| 442			| 79.687996 		| 477			| 275.421997		|
sincos cos	|0.0000001900	|			|			|			|			|
asin 		|0.0000003430	| 74			| 74.031998 		| 581			| 428.734009		|
acos 		|0.0000004770	| 76			| 76.000000 		| 532			| 383.209991		|
atan 		|0.0000005360	| 80			| 80.015999 		| 484			| 370.967987		|
atan2 		|0.0000007150	| 117			| 104.681999 		| 756			| 480.250000		|

### Ethernet Performance

For Ethernet performance refer \ref enetlld_performance

\cond SOC_AM261X
### USB Performance

For USB benchmarking performance refer \ref USB_BENCHMARKING_PERFORMANCE
\endcond

### XIP Benchmark

Comparing data from \ref EXAMPLES_OPTIFLASH_XIP_BENCHMARK and \ref EXAMPLES_OPTIFLASH_OCRAM_BENCHMARK, execution time of a code which throws ~3 Million I-Cache Miss per seconds is 2.2 times slower when it runs from OCRAM. 

### Flash performance Benchmark

#### CPU Read

CPU with operating speed  : R5F with 500MHZ 

| Size(KB) | Time(us) | Throughput(Mbps) |
|----------|----------|------------------|
|        1 |      119 |        67.226891 |
|        2 |      236 |        67.796610 |
|        4 |      466 |        68.669528 |
|        8 |      929 |        68.891281 |
|       16 |     1839 |        69.603045 |
|       32 |     3702 |        69.151810 |
|       64 |     7405 |        69.142471 |
|      128 |    14807 |        69.156480 |
|      256 |    29607 |        69.172831 |
|      512 |    59203 |        69.185683 |

#### DMA read

CPU with operating speed  : R5F with 500MHZ 

| Size(KB) | Time(us) | Throughput(Mbps) |
|----------|----------|------------------|
|        1 |       18 |       444.444444 |
|        2 |       24 |       666.666667 |
|        4 |       37 |       864.864865 |
|        8 |       62 |      1032.258065 |
|       16 |      114 |      1122.807018 |
|       32 |      219 |      1168.949772 |
|       64 |      425 |      1204.705882 |
|      128 |      839 |      1220.500596 |
|      256 |     1668 |      1227.817746 |
|      512 |     3329 |      1230.399519 |
