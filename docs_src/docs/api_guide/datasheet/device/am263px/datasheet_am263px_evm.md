#  Datasheet {#DATASHEET_AM263PX_EVM}

[TOC]

## Introduction

This datasheet provides the performance numbers of various device drivers in MCU PLUS SDK for AM263Px

## Generic Setup details

SOC Details             | Values
------------------------|------------------------------
Core                    | R5F
Core Operating Speed    | 400 MHz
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
- Size of sbl_ospi mcelf image        : 299 KB
- Size of ipc_notify_echo             : 97 KB

Boot time breakdown                     |   Time (us)
----------------------------------------|--------------
ROM : init + SBL load from flash        |   22400
SBL : System Init                       |   518
SBL : Drivers_open                      |   94
SBL : LoadHsmRtFw                       |   10346
SBL : Board_driversOpen                 |   2325
SBL : CPU Load                          |   6498
SBL : SBL End                           |   23
SBL : Total time taken                  |   19807

- Please note that the total time taken provided at the end is not including the ROM boot time.

### SBL OSPI SWAP performance

- Software/Application used           : sbl_ospi_swap and hello_world
- Size of sbl_ospi mcelf image        : 299 KB
- Size of hello_world                 : 30 KB

Boot time breakdown                     |   Time (us)
----------------------------------------|--------------
ROM : init + SBL load from flash        |   22400
SBL : System Init                       |   558
SBL : Drivers_open                      |   112
SBL : LoadHsmRtFw                       |   7943
SBL : Board_driversOpen                 |   2597
SBL : CPU Load                          |   4731
SBL : SBL End                           |   7
SBL : Total time taken                  |   15951

- Please note that the total time taken provided at the end is not including the ROM boot time.

### SBL OSPI Fastboot performance

Please check out the secure boot times using the boot time calculator tool <a href="../boottime_calculator/index.html">here</a>. 

### SBL SD MULTICORE ELF performance

- Software/Application used           : sbl_sd_multicore_elf and hello_world
- Size of sbl_sd mcelf image          : 311 KB
- Size of hello_world                 : 30 KB

Boot time breakdown                     |   Time (us)
----------------------------------------|--------------
ROM : init + SBL load from flash        |   22400
SBL : System Init                       |   400
SBL : Drivers_open                      |   136502
SBL : LoadHsmRtFw                       |   10591
SBL : Board_driversOpen                 |   2846
SBL : File read from SD card            |   9838
SBL : CPU Load                          |   5508
SBL : SBL End                           |   1
SBL : Total time taken                  |   165690

- Please note that the total time taken provided at the end is not including the ROM boot time.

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
 r5f0-0	| r5f0-1	|  1.96
 r5f0-0	| r5f1-0	|  1.91
 r5f0-0	| r5f1-1	|  2.00

#### IPC RPMSG

- 10000 messages are sent and average one way message latency is measured

Local Core  | Remote Core | Message Size | Average Message Latency (us)
------------|-------------|--------------|------------------------------
 r5f0-0	| r5f0-1	| 4	| 12.146
 r5f0-0	| r5f1-0	| 4	| 12.464
 r5f0-0	| r5f1-1	| 4	| 12.196
 r5f0-0	| r5f0-1	| 32	| 15.178
 r5f0-0	| r5f0-1	| 64	| 18.128
 r5f0-0	| r5f0-1	| 112	| 22.485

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
 400		| 08			|  8.62 Mbps / 371.32 us 	| 22.15 Mbps / 144.45 us 	|  0.92 Mbps / 3475.11 us
 200		| 16			| 17.44 Mbps / 183.46 us 	| 28.59 Mbps / 111.93 us 	|  0.96 Mbps / 3346.73 us
 100		| 32			| 31.58 Mbps / 101.33 us 	| 33.48 Mbps / 95.58 us 	|  0.97 Mbps / 3282.77 us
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
- Begin tick       : 70
- End tick         : 10242287
- Total ticks      : 10242217
- Total time (secs): 10.242217
- Iterations/Sec   : 1464.526674
- Iterations       : 15000
- Memory location  : STACK
- seedcrc          : 0xe9f5
- [0]crclist       : 0xe714
- [0]crcmatrix     : 0x1fd7
- [0]crcstate      : 0x8e3a
- [0]crcfinal      : 0x65c5
CoreMark 1.0 : 1464.526674 
CoreMark/MHz :3.661317 / STACK

### DHRYSTONE

- BEGIN cycle count:                         30
- END Cycle count:                           146628822
- USER cycle count:                          146628792

BENCHMARK Using clock 400000000
- Usertime in sec:                           0.366572
- Microseconds for one run through Dhrystone:   0.7 
- Dhrystones per Second:                     1363988.5 

Normalized MIPS/MHz:                         1.9408

### DTHE

### AES CMAC

- Software/Application used : test_dthe_aes_cmac_stream_unaligned 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| Key Length | Size | Performance (Mbps) | 
|------------|------|--------------------| 
| 256 |  32.00 KB | 176.368799 |
| 256 |  16.00 KB | 173.878206 |
| 256 |  8.00 KB | 173.341268 |
| 256 |  4.00 KB | 162.636490 |
| 256 |  2.00 KB | 144.079497 |
| 256 |  1024.00 B | 117.989342 |
| 256 |  512.00 B | 86.422618 |
| 128 |  32.00 KB | 177.075270 |
| 128 |  16.00 KB | 176.208753 |
| 128 |  8.00 KB | 173.258780 |
| 128 |  4.00 KB | 162.612277 |
| 128 |  2.00 KB | 143.229303 |
| 128 |  1024.00 B | 117.785766 |
| 128 |  512.00 B | 86.779661 |

### AES ECB

- Software/Application used : test_dthe_aes_ecb 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| Key Length | operation  | Size | Performance (Mbps) | 
|-------------|------------|------|-------------| 
| 256 | Encryption |  32.00 KB | 88.291620 |
| 256 | Decryption |  32.00 KB | 88.172609 |
| 256 | Encryption |  16.00 KB | 88.009723 |
| 256 | Decryption |  16.00 KB | 87.867975 |
| 256 | Encryption |  8.00 KB | 88.160970 |
| 256 | Decryption |  8.00 KB | 87.454795 |
| 256 | Encryption |  4.00 KB | 89.187074 |
| 256 | Decryption |  4.00 KB | 89.800560 |
| 256 | Encryption |  2.00 KB | 87.968966 |
| 256 | Decryption |  2.00 KB | 87.459464 |
| 256 | Encryption |  1024.00 B | 84.494985 |
| 256 | Decryption |  1024.00 B | 84.247333 |
| 256 | Encryption |  512.00 B | 77.326789 |
| 256 | Decryption |  512.00 B | 77.363302 |
| 128 | Encryption |  32.00 KB | 95.854294 |
| 128 | Decryption |  32.00 KB | 95.709932 |
| 128 | Encryption |  16.00 KB | 95.644893 |
| 128 | Decryption |  16.00 KB | 95.431627 |
| 128 | Encryption |  8.00 KB | 95.320931 |
| 128 | Decryption |  8.00 KB | 95.395510 |
| 128 | Encryption |  4.00 KB | 96.806405 |
| 128 | Decryption |  4.00 KB | 97.516554 |
| 128 | Encryption |  2.00 KB | 95.032047 |
| 128 | Decryption |  2.00 KB | 95.777859 |
| 128 | Encryption |  1024.00 B | 90.820399 |
| 128 | Decryption |  1024.00 B | 90.752486 |
| 128 | Encryption |  512.00 B | 82.170620 |
| 128 | Decryption |  512.00 B | 82.468415 |

### AES ECB STREAM

- Software/Application used : test_dthe_aes_ecb_stream 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| Key Length | operation  | Size | Stream Size | Performance (Mbps) | 
|------------|------------|------|-------------|--------------------| 
| 256 | Encryption |  512.00 B | 256 | 61.109246 |
| 256 | Decryption |  512.00 B | 256 | 65.696299 |
| 256 | Encryption |  1024.00 B | 256 | 71.768365 |
| 256 | Decryption |  1024.00 B | 256 | 73.198410 |
| 256 | Encryption |  1024.00 B | 512 | 77.575758 |
| 256 | Decryption |  1024.00 B | 512 | 77.495034 |
| 256 | Encryption |  2.00 KB | 256 | 75.391128 |
| 256 | Decryption |  2.00 KB | 256 | 76.942765 |
| 256 | Encryption |  2.00 KB | 512 | 81.896455 |
| 256 | Decryption |  2.00 KB | 512 | 81.881106 |
| 256 | Encryption |  2.00 KB | 1024 | 84.077643 |
| 256 | Decryption |  2.00 KB | 1024 | 84.338404 |
| 256 | Encryption |  4.00 KB | 256 | 77.857771 |
| 256 | Decryption |  4.00 KB | 256 | 78.937637 |
| 256 | Encryption |  4.00 KB | 512 | 83.928514 |
| 256 | Decryption |  4.00 KB | 512 | 84.019974 |
| 256 | Encryption |  4.00 KB | 1024 | 86.959291 |
| 256 | Decryption |  4.00 KB | 1024 | 86.573888 |
| 256 | Encryption |  4.00 KB | 2048 | 88.447420 |
| 256 | Decryption |  4.00 KB | 2048 | 88.109115 |
| 256 | Encryption |  8.00 KB | 256 | 77.859390 |
| 256 | Decryption |  8.00 KB | 256 | 77.856846 |
| 256 | Encryption |  8.00 KB | 512 | 82.809425 |
| 256 | Decryption |  8.00 KB | 512 | 82.787980 |
| 256 | Encryption |  8.00 KB | 1024 | 85.761302 |
| 256 | Decryption |  8.00 KB | 1024 | 85.513714 |
| 256 | Encryption |  8.00 KB | 2048 | 86.865065 |
| 256 | Decryption |  8.00 KB | 2048 | 86.688404 |
| 256 | Encryption |  8.00 KB | 4096 | 87.655109 |
| 256 | Decryption |  8.00 KB | 4096 | 87.629617 |
| 256 | Encryption |  16.00 KB | 256 | 77.515543 |
| 256 | Decryption |  16.00 KB | 256 | 77.543287 |
| 256 | Encryption |  16.00 KB | 512 | 82.451425 |
| 256 | Decryption |  16.00 KB | 512 | 82.312786 |
| 256 | Encryption |  16.00 KB | 1024 | 85.168513 |
| 256 | Decryption |  16.00 KB | 1024 | 84.852722 |
| 256 | Encryption |  16.00 KB | 2048 | 86.470653 |
| 256 | Decryption |  16.00 KB | 2048 | 86.413502 |
| 256 | Encryption |  16.00 KB | 4096 | 87.156035 |
| 256 | Decryption |  16.00 KB | 4096 | 87.139376 |
| 256 | Encryption |  16.00 KB | 8192 | 87.616584 |
| 256 | Decryption |  16.00 KB | 8192 | 87.461798 |
| 256 | Encryption |  32.00 KB | 256 | 77.699865 |
| 256 | Decryption |  32.00 KB | 256 | 77.674022 |
| 256 | Encryption |  32.00 KB | 512 | 82.668342 |
| 256 | Decryption |  32.00 KB | 512 | 82.528389 |
| 256 | Encryption |  32.00 KB | 1024 | 85.293144 |
| 256 | Decryption |  32.00 KB | 1024 | 85.193701 |
| 256 | Encryption |  32.00 KB | 2048 | 86.703672 |
| 256 | Decryption |  32.00 KB | 2048 | 86.643563 |
| 256 | Encryption |  32.00 KB | 4096 | 87.415644 |
| 256 | Decryption |  32.00 KB | 4096 | 87.394151 |
| 256 | Encryption |  32.00 KB | 8192 | 87.786394 |
| 256 | Decryption |  32.00 KB | 8192 | 87.762074 |
| 256 | Encryption |  32.00 KB | 16384 | 87.957381 |
| 256 | Decryption |  32.00 KB | 16384 | 87.957160 |
| 128 | Encryption |  512.00 B | 256 | 66.786238 |
| 128 | Decryption |  512.00 B | 256 | 68.898234 |
| 128 | Encryption |  1024.00 B | 256 | 76.911161 |
| 128 | Decryption |  1024.00 B | 256 | 77.689791 |
| 128 | Encryption |  1024.00 B | 512 | 83.216091 |
| 128 | Decryption |  1024.00 B | 512 | 83.167513 |
| 128 | Encryption |  2.00 KB | 256 | 81.088839 |
| 128 | Decryption |  2.00 KB | 256 | 82.109879 |
| 128 | Encryption |  2.00 KB | 512 | 88.065899 |
| 128 | Decryption |  2.00 KB | 512 | 87.158208 |
| 128 | Encryption |  2.00 KB | 1024 | 91.193209 |
| 128 | Decryption |  2.00 KB | 1024 | 91.204631 |
| 128 | Encryption |  4.00 KB | 256 | 84.102998 |
| 128 | Decryption |  4.00 KB | 256 | 83.995207 |
| 128 | Encryption |  4.00 KB | 512 | 90.464359 |
| 128 | Decryption |  4.00 KB | 512 | 90.610072 |
| 128 | Encryption |  4.00 KB | 1024 | 93.776919 |
| 128 | Decryption |  4.00 KB | 1024 | 94.012337 |
| 128 | Encryption |  4.00 KB | 2048 | 95.672993 |
| 128 | Decryption |  4.00 KB | 2048 | 95.897687 |
| 128 | Encryption |  8.00 KB | 256 | 82.486839 |
| 128 | Decryption |  8.00 KB | 256 | 83.041580 |
| 128 | Encryption |  8.00 KB | 512 | 89.121884 |
| 128 | Decryption |  8.00 KB | 512 | 88.877738 |
| 128 | Encryption |  8.00 KB | 1024 | 92.753951 |
| 128 | Decryption |  8.00 KB | 1024 | 92.116101 |
| 128 | Encryption |  8.00 KB | 2048 | 94.237759 |
| 128 | Decryption |  8.00 KB | 2048 | 94.014360 |
| 128 | Encryption |  8.00 KB | 4096 | 95.227094 |
| 128 | Decryption |  8.00 KB | 4096 | 95.257891 |
| 128 | Encryption |  16.00 KB | 256 | 82.595606 |
| 128 | Decryption |  16.00 KB | 256 | 82.595997 |
| 128 | Encryption |  16.00 KB | 512 | 88.732583 |
| 128 | Decryption |  16.00 KB | 512 | 88.427132 |
| 128 | Encryption |  16.00 KB | 1024 | 91.964378 |
| 128 | Decryption |  16.00 KB | 1024 | 91.643361 |
| 128 | Encryption |  16.00 KB | 2048 | 93.652458 |
| 128 | Decryption |  16.00 KB | 2048 | 93.400364 |
| 128 | Encryption |  16.00 KB | 4096 | 94.549953 |
| 128 | Decryption |  16.00 KB | 4096 | 94.384676 |
| 128 | Encryption |  16.00 KB | 8192 | 95.042211 |
| 128 | Decryption |  16.00 KB | 8192 | 94.901657 |
| 128 | Encryption |  32.00 KB | 256 | 82.694159 |
| 128 | Decryption |  32.00 KB | 256 | 82.733503 |
| 128 | Encryption |  32.00 KB | 512 | 88.860189 |
| 128 | Decryption |  32.00 KB | 512 | 88.753913 |
| 128 | Encryption |  32.00 KB | 1024 | 92.148724 |
| 128 | Decryption |  32.00 KB | 1024 | 92.069351 |
| 128 | Encryption |  32.00 KB | 2048 | 93.844817 |
| 128 | Decryption |  32.00 KB | 2048 | 93.833312 |
| 128 | Encryption |  32.00 KB | 4096 | 94.861734 |
| 128 | Decryption |  32.00 KB | 4096 | 94.685533 |
| 128 | Encryption |  32.00 KB | 8192 | 95.269748 |
| 128 | Decryption |  32.00 KB | 8192 | 95.253045 |
| 128 | Encryption |  32.00 KB | 16384 | 95.457603 |
| 128 | Decryption |  32.00 KB | 16384 | 95.479420 |

### AES CBC

- Software/Application used : test_dthe_aes_cbc 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| Key Length | operation  | Size | Performance (Mbps) | 
|-------------|------------|------|-------------| 
| 256 | Encryption |  32.00 KB | 88.127479 |
| 256 | Decryption |  32.00 KB | 88.148667 |
| 256 | Encryption |  16.00 KB | 88.178912 |
| 256 | Decryption |  16.00 KB | 88.044898 |
| 256 | Encryption |  8.00 KB | 87.640457 |
| 256 | Decryption |  8.00 KB | 87.647196 |
| 256 | Encryption |  4.00 KB | 88.891903 |
| 256 | Decryption |  4.00 KB | 89.705299 |
| 256 | Encryption |  2.00 KB | 88.136961 |
| 256 | Decryption |  2.00 KB | 87.543581 |
| 256 | Encryption |  1024.00 B | 84.599695 |
| 256 | Decryption |  1024.00 B | 84.436199 |
| 256 | Encryption |  512.00 B | 77.275729 |
| 256 | Decryption |  512.00 B | 77.656650 |
| 128 | Encryption |  32.00 KB | 95.681112 |
| 128 | Decryption |  32.00 KB | 95.740081 |
| 128 | Encryption |  16.00 KB | 95.487072 |
| 128 | Decryption |  16.00 KB | 95.546063 |
| 128 | Encryption |  8.00 KB | 96.009728 |
| 128 | Decryption |  8.00 KB | 95.714213 |
| 128 | Encryption |  4.00 KB | 96.571744 |
| 128 | Decryption |  4.00 KB | 97.194044 |
| 128 | Encryption |  2.00 KB | 95.548849 |
| 128 | Decryption |  2.00 KB | 95.932079 |
| 128 | Encryption |  1024.00 B | 90.921199 |
| 128 | Decryption |  1024.00 B | 91.247807 |
| 128 | Encryption |  512.00 B | 82.265515 |
| 128 | Decryption |  512.00 B | 82.898199 |

### AES CBC

- Software/Application used : test_dthe_aes_cbc_stream 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| Key Length | operation  | Size | Stream Size | Performance (Mbps) | 
|------------|------------|------|-------------|--------------------| 
| 256 | Encryption |  512.00 B | 256 | 60.627590 |
| 256 | Decryption |  512.00 B | 256 | 65.090779 |
| 256 | Encryption |  1024.00 B | 256 | 70.353830 |
| 256 | Decryption |  1024.00 B | 256 | 71.744795 |
| 256 | Encryption |  1024.00 B | 512 | 76.366263 |
| 256 | Decryption |  1024.00 B | 512 | 76.405438 |
| 256 | Encryption |  2.00 KB | 256 | 74.755609 |
| 256 | Decryption |  2.00 KB | 256 | 75.561500 |
| 256 | Encryption |  2.00 KB | 512 | 81.005649 |
| 256 | Decryption |  2.00 KB | 512 | 80.991633 |
| 256 | Encryption |  2.00 KB | 1024 | 83.511946 |
| 256 | Decryption |  2.00 KB | 1024 | 83.644114 |
| 256 | Encryption |  4.00 KB | 256 | 76.870565 |
| 256 | Decryption |  4.00 KB | 256 | 77.762616 |
| 256 | Encryption |  4.00 KB | 512 | 83.181763 |
| 256 | Decryption |  4.00 KB | 512 | 83.333545 |
| 256 | Encryption |  4.00 KB | 1024 | 86.182818 |
| 256 | Decryption |  4.00 KB | 1024 | 86.349173 |
| 256 | Encryption |  4.00 KB | 2048 | 88.078918 |
| 256 | Decryption |  4.00 KB | 2048 | 87.699977 |
| 256 | Encryption |  8.00 KB | 256 | 76.461375 |
| 256 | Decryption |  8.00 KB | 256 | 76.678318 |
| 256 | Encryption |  8.00 KB | 512 | 82.090595 |
| 256 | Decryption |  8.00 KB | 512 | 82.294698 |
| 256 | Encryption |  8.00 KB | 1024 | 85.182213 |
| 256 | Decryption |  8.00 KB | 1024 | 85.217657 |
| 256 | Encryption |  8.00 KB | 2048 | 86.736878 |
| 256 | Decryption |  8.00 KB | 2048 | 86.689551 |
| 256 | Encryption |  8.00 KB | 4096 | 87.601212 |
| 256 | Decryption |  8.00 KB | 4096 | 87.241456 |
| 256 | Encryption |  16.00 KB | 256 | 76.498079 |
| 256 | Decryption |  16.00 KB | 256 | 76.532696 |
| 256 | Encryption |  16.00 KB | 512 | 81.955728 |
| 256 | Decryption |  16.00 KB | 512 | 81.760439 |
| 256 | Encryption |  16.00 KB | 1024 | 84.782879 |
| 256 | Decryption |  16.00 KB | 1024 | 84.673065 |
| 256 | Encryption |  16.00 KB | 2048 | 86.332537 |
| 256 | Decryption |  16.00 KB | 2048 | 86.155484 |
| 256 | Encryption |  16.00 KB | 4096 | 87.129674 |
| 256 | Decryption |  16.00 KB | 4096 | 86.877300 |
| 256 | Encryption |  16.00 KB | 8192 | 87.477705 |
| 256 | Decryption |  16.00 KB | 8192 | 87.378275 |
| 256 | Encryption |  32.00 KB | 256 | 76.770780 |
| 256 | Decryption |  32.00 KB | 256 | 76.774265 |
| 256 | Encryption |  32.00 KB | 512 | 82.117145 |
| 256 | Decryption |  32.00 KB | 512 | 82.073439 |
| 256 | Encryption |  32.00 KB | 1024 | 85.023697 |
| 256 | Decryption |  32.00 KB | 1024 | 84.995027 |
| 256 | Encryption |  32.00 KB | 2048 | 86.556093 |
| 256 | Decryption |  32.00 KB | 2048 | 86.472151 |
| 256 | Encryption |  32.00 KB | 4096 | 87.361022 |
| 256 | Decryption |  32.00 KB | 4096 | 87.258372 |
| 256 | Encryption |  32.00 KB | 8192 | 87.772139 |
| 256 | Decryption |  32.00 KB | 8192 | 87.673945 |
| 256 | Encryption |  32.00 KB | 16384 | 87.918589 |
| 256 | Decryption |  32.00 KB | 16384 | 87.942627 |
| 128 | Encryption |  512.00 B | 256 | 65.287906 |
| 128 | Decryption |  512.00 B | 256 | 67.685698 |
| 128 | Encryption |  1024.00 B | 256 | 75.464050 |
| 128 | Decryption |  1024.00 B | 256 | 76.040192 |
| 128 | Encryption |  1024.00 B | 512 | 81.903619 |
| 128 | Decryption |  1024.00 B | 512 | 81.930241 |
| 128 | Encryption |  2.00 KB | 256 | 80.293062 |
| 128 | Decryption |  2.00 KB | 256 | 80.634882 |
| 128 | Encryption |  2.00 KB | 512 | 86.971985 |
| 128 | Decryption |  2.00 KB | 512 | 86.096770 |
| 128 | Encryption |  2.00 KB | 1024 | 90.400717 |
| 128 | Decryption |  2.00 KB | 1024 | 90.504336 |
| 128 | Encryption |  4.00 KB | 256 | 82.766808 |
| 128 | Decryption |  4.00 KB | 256 | 82.957487 |
| 128 | Encryption |  4.00 KB | 512 | 89.653757 |
| 128 | Decryption |  4.00 KB | 512 | 89.718807 |
| 128 | Encryption |  4.00 KB | 1024 | 93.114717 |
| 128 | Decryption |  4.00 KB | 1024 | 93.279721 |
| 128 | Encryption |  4.00 KB | 2048 | 95.080992 |
| 128 | Decryption |  4.00 KB | 2048 | 95.393080 |
| 128 | Encryption |  8.00 KB | 256 | 81.728194 |
| 128 | Decryption |  8.00 KB | 256 | 81.748583 |
| 128 | Encryption |  8.00 KB | 512 | 88.264865 |
| 128 | Decryption |  8.00 KB | 512 | 88.228028 |
| 128 | Encryption |  8.00 KB | 1024 | 92.196771 |
| 128 | Decryption |  8.00 KB | 1024 | 91.716144 |
| 128 | Encryption |  8.00 KB | 2048 | 93.747072 |
| 128 | Decryption |  8.00 KB | 2048 | 93.985709 |
| 128 | Encryption |  8.00 KB | 4096 | 94.933963 |
| 128 | Decryption |  8.00 KB | 4096 | 95.222251 |
| 128 | Encryption |  16.00 KB | 256 | 81.373400 |
| 128 | Decryption |  16.00 KB | 256 | 81.495586 |
| 128 | Encryption |  16.00 KB | 512 | 87.962620 |
| 128 | Decryption |  16.00 KB | 512 | 87.773535 |
| 128 | Encryption |  16.00 KB | 1024 | 91.505965 |
| 128 | Decryption |  16.00 KB | 1024 | 91.461268 |
| 128 | Encryption |  16.00 KB | 2048 | 93.447476 |
| 128 | Decryption |  16.00 KB | 2048 | 93.325881 |
| 128 | Encryption |  16.00 KB | 4096 | 94.420882 |
| 128 | Decryption |  16.00 KB | 4096 | 94.170729 |
| 128 | Encryption |  16.00 KB | 8192 | 94.908701 |
| 128 | Decryption |  16.00 KB | 8192 | 94.781048 |
| 128 | Encryption |  32.00 KB | 256 | 81.582135 |
| 128 | Decryption |  32.00 KB | 256 | 81.719086 |
| 128 | Encryption |  32.00 KB | 512 | 88.202721 |
| 128 | Decryption |  32.00 KB | 512 | 88.079288 |
| 128 | Encryption |  32.00 KB | 1024 | 91.813074 |
| 128 | Decryption |  32.00 KB | 1024 | 91.758280 |
| 128 | Encryption |  32.00 KB | 2048 | 93.700578 |
| 128 | Decryption |  32.00 KB | 2048 | 93.603217 |
| 128 | Encryption |  32.00 KB | 4096 | 94.743795 |
| 128 | Decryption |  32.00 KB | 4096 | 94.531627 |
| 128 | Encryption |  32.00 KB | 8192 | 95.163400 |
| 128 | Decryption |  32.00 KB | 8192 | 95.191736 |
| 128 | Encryption |  32.00 KB | 16384 | 95.478638 |
| 128 | Decryption |  32.00 KB | 16384 | 95.308195 |

### SHA

- Software/Application used : test_dthe_sha 
- Code Placement            : OCMC 
- Data Placement            : OCMC 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| SHA | Size | Performance (Mbps) | 
|-----|------|-------------| 
| 512 |  32.00 KB | 283.534556 |
| 512 |  16.00 KB | 282.697523 |
| 512 |  8.00 KB | 279.170616 |
| 512 |  4.00 KB | 272.595304 |
| 512 |  2.00 KB | 260.084134 |
| 512 |  1024.00 B | 239.217404 |
| 512 |  512.00 B | 205.751601 |
| 256 |  32.00 KB | 274.260127 |
| 256 |  16.00 KB | 273.292987 |
| 256 |  8.00 KB | 269.495847 |
| 256 |  4.00 KB | 265.666741 |
| 256 |  2.00 KB | 256.460828 |
| 256 |  1024.00 B | 239.479646 |
| 256 |  512.00 B | 213.055917 |
| 384 |  32.00 KB | 284.006078 |
| 384 |  16.00 KB | 282.676185 |
| 384 |  8.00 KB | 277.862693 |
| 384 |  4.00 KB | 272.947252 |
| 384 |  2.00 KB | 260.580517 |
| 384 |  1024.00 B | 239.444647 |
| 384 |  512.00 B | 204.467740 |
| 224 |  32.00 KB | 284.170788 |
| 224 |  16.00 KB | 282.113397 |
| 224 |  8.00 KB | 279.503993 |
| 224 |  4.00 KB | 273.072356 |
| 224 |  2.00 KB | 260.964441 |
| 224 |  1024.00 B | 239.795097 |
| 224 |  512.00 B | 206.738170 |
| 1 |  32.00 KB | 284.026079 |
| 1 |  16.00 KB | 282.633517 |
| 1 |  8.00 KB | 279.378883 |
| 1 |  4.00 KB | 272.850660 |
| 1 |  2.00 KB | 260.239050 |
| 1 |  1024.00 B | 239.322232 |
| 1 |  512.00 B | 205.313283 |


### AES CTR

- Software/Application used : test_dthe_aes_ctr_stream 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| Key Length | operation  | Size | Stream Size | Performance (Mbps) | 
|------------|------------|------|-------------|--------------------| 
| 256 | Encryption |  512.00 B | 256 | 60.370684 |
| 256 | Decryption |  512.00 B | 256 | 63.937561 |
| 256 | Encryption |  1024.00 B | 256 | 70.779333 |
| 256 | Decryption |  1024.00 B | 256 | 72.014417 |
| 256 | Encryption |  1024.00 B | 512 | 75.872928 |
| 256 | Decryption |  1024.00 B | 512 | 77.019626 |
| 256 | Encryption |  2.00 KB | 256 | 75.541467 |
| 256 | Decryption |  2.00 KB | 256 | 75.862388 |
| 256 | Encryption |  2.00 KB | 512 | 81.375799 |
| 256 | Decryption |  2.00 KB | 512 | 81.568237 |
| 256 | Encryption |  2.00 KB | 1024 | 84.185646 |
| 256 | Decryption |  2.00 KB | 1024 | 84.099221 |
| 256 | Encryption |  4.00 KB | 256 | 77.589993 |
| 256 | Decryption |  4.00 KB | 256 | 78.265023 |
| 256 | Encryption |  4.00 KB | 512 | 83.859782 |
| 256 | Decryption |  4.00 KB | 512 | 83.710890 |
| 256 | Encryption |  4.00 KB | 1024 | 86.633971 |
| 256 | Decryption |  4.00 KB | 1024 | 86.445418 |
| 256 | Encryption |  4.00 KB | 2048 | 88.154151 |
| 256 | Decryption |  4.00 KB | 2048 | 88.120962 |
| 256 | Encryption |  8.00 KB | 256 | 77.346638 |
| 256 | Decryption |  8.00 KB | 256 | 77.748317 |
| 256 | Encryption |  8.00 KB | 512 | 82.619946 |
| 256 | Decryption |  8.00 KB | 512 | 82.740162 |
| 256 | Encryption |  8.00 KB | 1024 | 85.281420 |
| 256 | Decryption |  8.00 KB | 1024 | 85.376133 |
| 256 | Encryption |  8.00 KB | 2048 | 86.915178 |
| 256 | Decryption |  8.00 KB | 2048 | 86.882051 |
| 256 | Encryption |  8.00 KB | 4096 | 87.694989 |
| 256 | Decryption |  8.00 KB | 4096 | 87.667715 |
| 256 | Encryption |  16.00 KB | 256 | 77.395164 |
| 256 | Decryption |  16.00 KB | 256 | 77.389109 |
| 256 | Encryption |  16.00 KB | 512 | 82.378876 |
| 256 | Decryption |  16.00 KB | 512 | 82.275585 |
| 256 | Encryption |  16.00 KB | 1024 | 85.111826 |
| 256 | Decryption |  16.00 KB | 1024 | 84.867831 |
| 256 | Encryption |  16.00 KB | 2048 | 86.384030 |
| 256 | Decryption |  16.00 KB | 2048 | 86.351448 |
| 256 | Encryption |  16.00 KB | 4096 | 87.121566 |
| 256 | Decryption |  16.00 KB | 4096 | 87.027711 |
| 256 | Encryption |  16.00 KB | 8192 | 87.565367 |
| 256 | Decryption |  16.00 KB | 8192 | 87.302179 |
| 256 | Encryption |  32.00 KB | 256 | 77.493774 |
| 256 | Decryption |  32.00 KB | 256 | 77.658088 |
| 256 | Encryption |  32.00 KB | 512 | 82.637461 |
| 256 | Decryption |  32.00 KB | 512 | 82.454408 |
| 256 | Encryption |  32.00 KB | 1024 | 85.263945 |
| 256 | Decryption |  32.00 KB | 1024 | 85.196954 |
| 256 | Encryption |  32.00 KB | 2048 | 86.653874 |
| 256 | Decryption |  32.00 KB | 2048 | 86.610715 |
| 256 | Encryption |  32.00 KB | 4096 | 87.401217 |
| 256 | Decryption |  32.00 KB | 4096 | 87.337665 |
| 256 | Encryption |  32.00 KB | 8192 | 87.756566 |
| 256 | Decryption |  32.00 KB | 8192 | 87.748267 |
| 256 | Encryption |  32.00 KB | 16384 | 88.048521 |
| 256 | Decryption |  32.00 KB | 16384 | 87.811757 |
| 128 | Encryption |  512.00 B | 256 | 65.622622 |
| 128 | Decryption |  512.00 B | 256 | 68.494983 |
| 128 | Encryption |  1024.00 B | 256 | 75.004578 |
| 128 | Decryption |  1024.00 B | 256 | 76.618032 |
| 128 | Encryption |  1024.00 B | 512 | 82.195354 |
| 128 | Decryption |  1024.00 B | 512 | 82.387549 |
| 128 | Encryption |  2.00 KB | 256 | 79.204283 |
| 128 | Decryption |  2.00 KB | 256 | 81.018667 |
| 128 | Encryption |  2.00 KB | 512 | 87.310321 |
| 128 | Decryption |  2.00 KB | 512 | 87.471137 |
| 128 | Encryption |  2.00 KB | 1024 | 90.765055 |
| 128 | Decryption |  2.00 KB | 1024 | 89.798715 |
| 128 | Encryption |  4.00 KB | 256 | 82.033309 |
| 128 | Decryption |  4.00 KB | 256 | 83.417341 |
| 128 | Encryption |  4.00 KB | 512 | 89.944142 |
| 128 | Decryption |  4.00 KB | 512 | 90.312890 |
| 128 | Encryption |  4.00 KB | 1024 | 93.799737 |
| 128 | Decryption |  4.00 KB | 1024 | 93.461969 |
| 128 | Encryption |  4.00 KB | 2048 | 95.650651 |
| 128 | Decryption |  4.00 KB | 2048 | 95.670898 |
| 128 | Encryption |  8.00 KB | 256 | 82.359594 |
| 128 | Decryption |  8.00 KB | 256 | 83.027115 |
| 128 | Encryption |  8.00 KB | 512 | 88.991184 |
| 128 | Decryption |  8.00 KB | 512 | 88.748654 |
| 128 | Encryption |  8.00 KB | 1024 | 92.356582 |
| 128 | Decryption |  8.00 KB | 1024 | 92.091507 |
| 128 | Encryption |  8.00 KB | 2048 | 94.048426 |
| 128 | Decryption |  8.00 KB | 2048 | 94.192723 |
| 128 | Encryption |  8.00 KB | 4096 | 95.085131 |
| 128 | Decryption |  8.00 KB | 4096 | 94.857701 |
| 128 | Encryption |  16.00 KB | 256 | 82.307617 |
| 128 | Decryption |  16.00 KB | 256 | 82.337735 |
| 128 | Encryption |  16.00 KB | 512 | 88.448464 |
| 128 | Decryption |  16.00 KB | 512 | 88.398505 |
| 128 | Encryption |  16.00 KB | 1024 | 91.829557 |
| 128 | Decryption |  16.00 KB | 1024 | 91.650570 |
| 128 | Encryption |  16.00 KB | 2048 | 93.626703 |
| 128 | Decryption |  16.00 KB | 2048 | 93.293664 |
| 128 | Encryption |  16.00 KB | 4096 | 94.507004 |
| 128 | Decryption |  16.00 KB | 4096 | 94.182909 |
| 128 | Encryption |  16.00 KB | 8192 | 94.910075 |
| 128 | Decryption |  16.00 KB | 8192 | 94.769226 |
| 128 | Encryption |  32.00 KB | 256 | 82.547165 |
| 128 | Decryption |  32.00 KB | 256 | 82.659675 |
| 128 | Encryption |  32.00 KB | 512 | 88.734685 |
| 128 | Decryption |  32.00 KB | 512 | 88.695280 |
| 128 | Encryption |  32.00 KB | 1024 | 92.105501 |
| 128 | Decryption |  32.00 KB | 1024 | 92.054479 |
| 128 | Encryption |  32.00 KB | 2048 | 93.793276 |
| 128 | Decryption |  32.00 KB | 2048 | 93.806953 |
| 128 | Encryption |  32.00 KB | 4096 | 94.765715 |
| 128 | Decryption |  32.00 KB | 4096 | 94.628112 |
| 128 | Encryption |  32.00 KB | 8192 | 95.211270 |
| 128 | Decryption |  32.00 KB | 8192 | 95.253045 |
| 128 | Encryption |  32.00 KB | 16384 | 95.518994 |
| 128 | Decryption |  32.00 KB | 16384 | 95.360461 |

### AES CTR

- Software/Application used : test_dthe_aes_ctr 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| Key Length | operation  | Size | Performance (Mbps) | 
|-------------|------------|------|-------------| 
| 256 | Encryption |  32.00 KB | 88.040241 |
| 256 | Decryption |  32.00 KB | 88.152002 |
| 256 | Encryption |  16.00 KB | 87.943438 |
| 256 | Decryption |  16.00 KB | 87.942848 |
| 256 | Encryption |  8.00 KB | 87.346686 |
| 256 | Decryption |  8.00 KB | 88.057912 |
| 256 | Encryption |  4.00 KB | 88.737238 |
| 256 | Decryption |  4.00 KB | 89.391449 |
| 256 | Encryption |  2.00 KB | 87.573996 |
| 256 | Decryption |  2.00 KB | 87.862822 |
| 256 | Encryption |  1024.00 B | 82.835330 |
| 256 | Decryption |  1024.00 B | 83.487477 |
| 256 | Encryption |  512.00 B | 75.028621 |
| 256 | Decryption |  512.00 B | 76.162142 |
| 128 | Encryption |  32.00 KB | 95.887076 |
| 128 | Decryption |  32.00 KB | 95.761152 |
| 128 | Encryption |  16.00 KB | 95.307242 |
| 128 | Decryption |  16.00 KB | 95.455605 |
| 128 | Encryption |  8.00 KB | 95.088925 |
| 128 | Decryption |  8.00 KB | 95.485507 |
| 128 | Encryption |  4.00 KB | 96.548981 |
| 128 | Decryption |  4.00 KB | 97.687349 |
| 128 | Encryption |  2.00 KB | 94.775051 |
| 128 | Decryption |  2.00 KB | 94.553534 |
| 128 | Encryption |  1024.00 B | 89.576556 |
| 128 | Decryption |  1024.00 B | 89.836875 |
| 128 | Encryption |  512.00 B | 80.286176 |
| 128 | Decryption |  512.00 B | 81.695338 |

### HMAC SHA

- Software/Application used : test_dthe_hmac_sha 
- Code Placement            : OCMC 
- Data Placement            : OCMC 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| SHA | Size | Performance (Mbps) | 
|-----|------|-------------| 
| 512 |  32.00 KB | 281.716992 |
| 512 |  16.00 KB | 278.315523 |
| 512 |  8.00 KB | 270.081701 |
| 512 |  4.00 KB | 257.463317 |
| 512 |  2.00 KB | 234.618552 |
| 512 |  1024.00 B | 194.388088 |
| 512 |  512.00 B | 152.140403 |
| 256 |  32.00 KB | 272.658389 |
| 256 |  16.00 KB | 270.205584 |
| 256 |  8.00 KB | 264.971243 |
| 256 |  4.00 KB | 255.167715 |
| 256 |  2.00 KB | 237.011320 |
| 256 |  1024.00 B | 208.275599 |
| 256 |  512.00 B | 167.439959 |

### AES CMAC

- Software/Application used : test_athe_aes_cmac 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| Key Length | Size | Performance (Mbps) | 
|------------|------|--------------------| 
| 256 |  32.00 KB | 228.846792 |
| 256 |  16.00 KB | 227.110010 |
| 256 |  8.00 KB | 222.366992 |
| 256 |  4.00 KB | 207.655260 |
| 256 |  2.00 KB | 179.452355 |
| 256 |  1024.00 B | 141.466995 |
| 256 |  512.00 B | 99.471799 |
| 128 |  32.00 KB | 228.656660 |
| 128 |  16.00 KB | 224.586414 |
| 128 |  8.00 KB | 224.428749 |
| 128 |  4.00 KB | 207.931975 |
| 128 |  2.00 KB | 180.128082 |
| 128 |  1024.00 B | 141.828255 |
| 128 |  512.00 B | 99.671493 |

### AES CMAC

- Software/Application used : test_dthe_aes_cmac_stream 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| Key Length | Input Data Size   | Stream Size        | Performance (Mbps) | 
|------------|-------------------|--------------------|--------------------| 
| 256        |      32.00 KB     |        512        |      176.036585      |
| 256        |      32.00 KB     |        1024        |      198.845886      |
| 256        |      32.00 KB     |        2048        |      211.361708      |
| 256        |      32.00 KB     |        4096        |      219.857674      |
| 256        |      32.00 KB     |        8192        |      223.031046      |
| 256        |      32.00 KB     |        16384        |      226.513436      |
| 256        |      16.00 KB     |        512        |      176.582645      |
| 256        |      16.00 KB     |        1024        |      201.557755      |
| 256        |      16.00 KB     |        2048        |      215.438983      |
| 256        |      16.00 KB     |        4096        |      223.982911      |
| 256        |      16.00 KB     |        8192        |      227.239945      |
| 256        |      8.00 KB     |        512        |      173.530599      |
| 256        |      8.00 KB     |        1024        |      196.222913      |
| 256        |      8.00 KB     |        2048        |      208.876353      |
| 256        |      8.00 KB     |        4096        |      216.997641      |
| 256        |      4.00 KB     |        512        |      161.775342      |
| 256        |      4.00 KB     |        1024        |      182.658380      |
| 256        |      4.00 KB     |        2048        |      194.362145      |
| 256        |      2.00 KB     |        512        |      144.517950      |
| 256        |      2.00 KB     |        1024        |      160.651076      |
| 256        |      1024.00 B     |        512        |      117.806939      |
| 128        |      32.00 KB     |        512        |      176.745158      |
| 128        |      32.00 KB     |        1024        |      199.143848      |
| 128        |      32.00 KB     |        2048        |      212.220677      |
| 128        |      32.00 KB     |        4096        |      219.048872      |
| 128        |      32.00 KB     |        8192        |      222.778958      |
| 128        |      32.00 KB     |        16384        |      226.470385      |
| 128        |      16.00 KB     |        512        |      176.010582      |
| 128        |      16.00 KB     |        1024        |      198.832689      |
| 128        |      16.00 KB     |        2048        |      215.207290      |
| 128        |      16.00 KB     |        4096        |      223.901606      |
| 128        |      16.00 KB     |        8192        |      227.767110      |
| 128        |      8.00 KB     |        512        |      173.214132      |
| 128        |      8.00 KB     |        1024        |      196.415513      |
| 128        |      8.00 KB     |        2048        |      209.027916      |
| 128        |      8.00 KB     |        4096        |      217.303436      |
| 128        |      4.00 KB     |        512        |      162.276064      |
| 128        |      4.00 KB     |        1024        |      183.186818      |
| 128        |      4.00 KB     |        2048        |      195.140543      |
| 128        |      2.00 KB     |        512        |      144.725394      |
| 128        |      2.00 KB     |        1024        |      161.204310      |
| 128        |      1024.00 B     |        512        |      118.240537      |

### EDMA

### EDMA MEMORY COPY BENCHMARK

EDMA Memory Copy Benchmark Numbers
Size in Bytes | Source Memory | Destination Memory | Transfer time(us)
--------------|---------------|--------------------|------------------
    1024      |      OCRAM    |     OCRAM          |    48   
    1024      |      TCMA     |     TCMA           |    45   
    1024      |      TCMB     |     TCMB           |    46   
    1024      |      OCRAM    |     TCMA           |    45   
    1024      |      TCMA     |     OCRAM          |    45      

### MATHLIB

### MATHLIB BENCHMARK

- Calculated for the 500 samples taken between 0 and 2 * Pi 
- Trignometric function timings compared between the optimized Mathlib mcusdk implementation and the compiler mathlib version
- The max error for each operation between the optimized Mathlib mcusdk functions and the compiler mathlib version is printed 
Function	| Err		| Max Cycles Mathlib (mcusdk) 	| avg cycles Mathlib (mcusdk) 	| max cycles mathlib (clang) 	| avg cycles mathlib (clang) 	|
----------------|---------------|-----------------------|-----------------------|-----------------------|-----------------------|
sin 		|0.0000007150	| 52			| 52.043999 		| 504			| 276.365997		|
cos  		|0.0000002870	| 65			| 65.038002 		| 524			| 277.641998		|
sincos sin  	|0.0000001790	| 79			| 78.961998 		| 477			| 275.205994		|
sincos cos	|0.0000001900	|			|			|			|			|
asin 		|0.0000003430	| 74			| 74.003998 		| 581			| 428.750000		|
acos 		|0.0000004770	| 76			| 76.000000 		| 872			| 384.085999		|
atan 		|0.0000005360	| 80			| 80.059998 		| 659			| 372.105988		|
atan2 		|0.0000007150	| 117			| 104.639999 		| 811			| 480.067993		|

### Ethernet Performance

For Ethernet performance refer \ref enetlld_performance

### XIP Benchmark

Comparing data from \ref EXAMPLES_OPTIFLASH_XIP_BENCHMARK and \ref EXAMPLES_OPTIFLASH_OCRAM_BENCHMARK, execution time of a code which throws ~3 Million I-Cache Miss per seconds is 2.2 times slower when it runs from OCRAM. 

### Flash performance Benchmark

#### CPU Read

CPU with operating speed  : R5F with 400MHZ 

| Size(KB) | Time(us) | Throughput(Mbps) |
|----------|----------|------------------|
|        1 |      143 |        55.944056 |
|        2 |      283 |        56.537102 |
|        4 |      558 |        57.347670 |
|        8 |     1114 |        57.450628 |
|       16 |     2220 |        57.657658 |
|       32 |     4439 |        57.670647 |
|       64 |     8868 |        57.735679 |
|      128 |    17735 |        57.738934 |
|      256 |    35484 |        57.716154 |
|      512 |    70956 |        57.725915 |

#### DMA Read

CPU with operating speed  : R5F with 400MHZ 

| Size(KB) | Time(us) | Throughput(Mbps) |
|----------|----------|------------------|
|        1 |       22 |       363.636364 |
|        2 |       30 |       533.333333 |
|        4 |       45 |       711.111111 |
|        8 |       77 |       831.168831 |
|       16 |      142 |       901.408451 |
|       32 |      273 |       937.728938 |
|       64 |      532 |       962.406015 |
|      128 |     1052 |       973.384030 |
|      256 |     2087 |       981.312889 |
|      512 |     4160 |       984.615385 |