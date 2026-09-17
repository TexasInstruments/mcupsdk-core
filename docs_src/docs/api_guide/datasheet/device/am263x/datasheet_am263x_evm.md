#  Datasheet {#DATASHEET_AM263X_EVM}

[TOC]

## Introduction

This datasheet provides the performance numbers of various device drivers in MCU PLUS SDK for AM263x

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

### SBL QSPI MULTICORE ELF performance

- Software/Application used           : sbl_qspi_multicore_elf and ipc_notify_echo
- Size of sbl_qspi mcelf image        : 252 KB
- Size of ipc_notify_echo             : 96 KB

Boot time breakdown                     |   Time (us)
----------------------------------------|--------------
ROM : init + SBL load from flash        |   22400
SBL : System Init                       |   156
SBL : Drivers_open                      |   38
SBL : LoadHsmRtFw                       |   9386
SBL : Board_driversOpen                 |   27
SBL : CPU Load                          |   7582
SBL : SBL End                           |   3
SBL : Total time taken                  |   17194

- Please note that the total time taken provided at the end is not including the ROM boot time.

### SBL QSPI Fastboot performance

Please check out the secure boot times using the boot time calculator tool <a href="../boottime_calculator/index.html">here</a> . 

### SBL SD MULTICORE ELF performance

- Software/Application used           : sbl_sd_multicore_elf and hello_world
- Size of sbl_qspi mcelf image        : 311 KB
- Size of hello_world                 : 30 KB

Boot time breakdown                     |   Time (us)
----------------------------------------|--------------
ROM : init + SBL load from flash        |   22400
SBL : System Init                       |   526
SBL : Drivers_open                      |   141679
SBL : LoadHsmRtFw                       |   9618
SBL : Board_driversOpen                 |   2951
SBL : File read from SD card            |   9718
SBL : CPU Load                          |   5581
SBL : SBL End                           |   1
SBL : Total time taken                  |   170077

- Please note that the total time taken provided at the end is not including the ROM boot time.

### EDMA

### EDMA MEMORY COPY BENCHMARK

EDMA Memory Copy Benchmark Numbers
Size in Bytes | Source Memory | Destination Memory | Transfer time(us)
--------------|---------------|--------------------|------------------
    1024      |      OCRAM    |     OCRAM          |    49   
    1024      |      TCMA     |     TCMA           |    46   
    1024      |      TCMB     |     TCMB           |    47   
    1024      |      OCRAM    |     TCMA           |    45   
    1024      |      TCMA     |     OCRAM          |    46   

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
 r5f0-0	| r5f0-1	|  1.90
 r5f0-0	| r5f1-0	|  1.85
 r5f0-0	| r5f1-1	|  1.89

#### IPC RPMSG

- 10000 messages are sent and average one way message latency is measured

Local Core  | Remote Core | Message Size | Average Message Latency (us)
------------|-------------|--------------|------------------------------
 r5f0-0	| r5f0-1	| 4	| 11.784
 r5f0-0	| r5f1-0	| 4	| 11.893
 r5f0-0	| r5f1-1	| 4	| 11.875
 r5f0-0	| r5f0-1	| 32	| 14.549
 r5f0-0	| r5f0-1	| 64	| 17.175
 r5f0-0	| r5f0-1	| 112	| 21.068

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
 400		| 08			|  8.61 Mbps / 371.64 us 	| 22.24 Mbps / 143.92 us 	|  0.91 Mbps / 3529.71 us
 200		| 16			| 17.43 Mbps / 183.63 us 	| 28.46 Mbps / 112.42 us 	|  0.95 Mbps / 3373.81 us
 100		| 32			| 31.58 Mbps / 101.34 us 	| 33.39 Mbps / 95.85 us 	|  0.97 Mbps / 3296.02 us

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
- Begin tick       : 71
- End tick         : 10235774
- Total ticks      : 10235703
- Total time (secs): 10.235703
- Iterations/Sec   : 1465.458699
- Iterations       : 15000
- Memory location  : STACK
- seedcrc          : 0xe9f5
- [0]crclist       : 0xe714
- [0]crcmatrix     : 0x1fd7
- [0]crcstate      : 0x8e3a
- [0]crcfinal      : 0x65c5
CoreMark 1.0 : 1465.458699 
CoreMark/MHz :3.663647 / STACK

### DHRYSTONE

- BEGIN cycle count:                         7
- END Cycle count:                           146129201
- USER cycle count:                          146129194

BENCHMARK Using clock 400000000
- Usertime in sec:                           0.365323
- Microseconds for one run through Dhrystone:   0.7 
- Dhrystones per Second:                     1368651.8 

Normalized MIPS/MHz:                         1.9474

### DTHE

### AES CMAC

- Software/Application used : test_dthe_aes_cmac_stream_unaligned 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| Key Length | Size | Performance (Mbps) | 
|------------|------|--------------------| 
| 256 |  32.00 KB | 189.331744 |
| 256 |  16.00 KB | 187.539750 |
| 256 |  8.00 KB | 185.558458 |
| 256 |  4.00 KB | 175.596163 |
| 256 |  2.00 KB | 155.541843 |
| 256 |  1024.00 B | 126.968382 |
| 256 |  512.00 B | 92.408347 |
| 128 |  32.00 KB | 189.563466 |
| 128 |  16.00 KB | 187.788288 |
| 128 |  8.00 KB | 185.000600 |
| 128 |  4.00 KB | 175.916680 |
| 128 |  2.00 KB | 154.690082 |
| 128 |  1024.00 B | 127.650954 |
| 128 |  512.00 B | 93.858845 |

### AES ECB

- Software/Application used : test_dthe_aes_ecb 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| Key Length | operation  | Size | Performance (Mbps) | 
|-------------|------------|------|-------------| 
| 256 | Encryption |  32.00 KB | 95.793871 |
| 256 | Decryption |  32.00 KB | 95.852629 |
| 256 | Encryption |  16.00 KB | 95.633553 |
| 256 | Decryption |  16.00 KB | 95.379370 |
| 256 | Encryption |  8.00 KB | 95.127226 |
| 256 | Decryption |  8.00 KB | 96.246255 |
| 256 | Encryption |  4.00 KB | 97.470143 |
| 256 | Decryption |  4.00 KB | 97.736882 |
| 256 | Encryption |  2.00 KB | 96.144592 |
| 256 | Decryption |  2.00 KB | 96.195397 |
| 256 | Encryption |  1024.00 B | 90.986838 |
| 256 | Decryption |  1024.00 B | 91.761411 |
| 256 | Encryption |  512.00 B | 83.771347 |
| 256 | Decryption |  512.00 B | 83.613167 |
| 128 | Encryption |  32.00 KB | 103.943521 |
| 128 | Decryption |  32.00 KB | 104.100271 |
| 128 | Encryption |  16.00 KB | 103.373977 |
| 128 | Decryption |  16.00 KB | 103.777689 |
| 128 | Encryption |  8.00 KB | 105.589121 |
| 128 | Decryption |  8.00 KB | 104.430687 |
| 128 | Encryption |  4.00 KB | 105.436234 |
| 128 | Decryption |  4.00 KB | 106.053030 |
| 128 | Encryption |  2.00 KB | 104.483132 |
| 128 | Decryption |  2.00 KB | 104.558145 |
| 128 | Encryption |  1024.00 B | 99.170752 |
| 128 | Decryption |  1024.00 B | 99.131750 |
| 128 | Encryption |  512.00 B | 89.962662 |
| 128 | Decryption |  512.00 B | 89.888627 |

### AES ECB

- Software/Application used : test_dthe_aes_ecb_stream 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| Key Length | operation  | Size | Stream Size | Performance (Mbps) | 
|------------|------------|------|-------------|--------------------| 
| 256 | Encryption |  512.00 B | 256 | 64.733307 |
| 256 | Decryption |  512.00 B | 256 | 70.076989 |
| 256 | Encryption |  1024.00 B | 256 | 77.324964 |
| 256 | Decryption |  1024.00 B | 256 | 77.954086 |
| 256 | Encryption |  1024.00 B | 512 | 83.988210 |
| 256 | Decryption |  1024.00 B | 512 | 83.876417 |
| 256 | Encryption |  2.00 KB | 256 | 82.375123 |
| 256 | Decryption |  2.00 KB | 256 | 82.485022 |
| 256 | Encryption |  2.00 KB | 512 | 87.947717 |
| 256 | Decryption |  2.00 KB | 512 | 88.433098 |
| 256 | Encryption |  2.00 KB | 1024 | 92.105744 |
| 256 | Decryption |  2.00 KB | 1024 | 91.928742 |
| 256 | Encryption |  4.00 KB | 256 | 84.503701 |
| 256 | Decryption |  4.00 KB | 256 | 84.636843 |
| 256 | Encryption |  4.00 KB | 512 | 90.967894 |
| 256 | Decryption |  4.00 KB | 512 | 90.997577 |
| 256 | Encryption |  4.00 KB | 1024 | 94.332371 |
| 256 | Decryption |  4.00 KB | 1024 | 94.483330 |
| 256 | Encryption |  4.00 KB | 2048 | 96.484306 |
| 256 | Decryption |  4.00 KB | 2048 | 96.322643 |
| 256 | Encryption |  8.00 KB | 256 | 82.796871 |
| 256 | Decryption |  8.00 KB | 256 | 83.110295 |
| 256 | Encryption |  8.00 KB | 512 | 89.172209 |
| 256 | Decryption |  8.00 KB | 512 | 89.141886 |
| 256 | Encryption |  8.00 KB | 1024 | 92.549612 |
| 256 | Decryption |  8.00 KB | 1024 | 92.711634 |
| 256 | Encryption |  8.00 KB | 2048 | 94.682284 |
| 256 | Decryption |  8.00 KB | 2048 | 94.391813 |
| 256 | Encryption |  8.00 KB | 4096 | 95.389956 |
| 256 | Decryption |  8.00 KB | 4096 | 95.395163 |
| 256 | Encryption |  16.00 KB | 256 | 82.808771 |
| 256 | Decryption |  16.00 KB | 256 | 82.642997 |
| 256 | Encryption |  16.00 KB | 512 | 88.730480 |
| 256 | Decryption |  16.00 KB | 512 | 88.638973 |
| 256 | Encryption |  16.00 KB | 1024 | 92.044136 |
| 256 | Decryption |  16.00 KB | 1024 | 91.820390 |
| 256 | Encryption |  16.00 KB | 2048 | 93.822397 |
| 256 | Decryption |  16.00 KB | 2048 | 93.437151 |
| 256 | Encryption |  16.00 KB | 4096 | 94.702636 |
| 256 | Decryption |  16.00 KB | 4096 | 94.381448 |
| 256 | Encryption |  16.00 KB | 8192 | 95.150533 |
| 256 | Decryption |  16.00 KB | 8192 | 94.903547 |
| 256 | Encryption |  32.00 KB | 256 | 82.738530 |
| 256 | Decryption |  32.00 KB | 256 | 82.846522 |
| 256 | Encryption |  32.00 KB | 512 | 88.842421 |
| 256 | Decryption |  32.00 KB | 512 | 88.830529 |
| 256 | Encryption |  32.00 KB | 1024 | 92.225558 |
| 256 | Decryption |  32.00 KB | 1024 | 92.086412 |
| 256 | Encryption |  32.00 KB | 2048 | 93.945038 |
| 256 | Decryption |  32.00 KB | 2048 | 93.859433 |
| 256 | Encryption |  32.00 KB | 4096 | 94.895731 |
| 256 | Decryption |  32.00 KB | 4096 | 94.750472 |
| 256 | Encryption |  32.00 KB | 8192 | 95.355865 |
| 256 | Decryption |  32.00 KB | 8192 | 95.268017 |
| 256 | Encryption |  32.00 KB | 16384 | 95.588306 |
| 256 | Decryption |  32.00 KB | 16384 | 95.473074 |
| 128 | Encryption |  512.00 B | 256 | 70.886514 |
| 128 | Decryption |  512.00 B | 256 | 74.327451 |
| 128 | Encryption |  1024.00 B | 256 | 82.534885 |
| 128 | Decryption |  1024.00 B | 256 | 83.897893 |
| 128 | Encryption |  1024.00 B | 512 | 90.469354 |
| 128 | Decryption |  1024.00 B | 512 | 90.324715 |
| 128 | Encryption |  2.00 KB | 256 | 87.237101 |
| 128 | Decryption |  2.00 KB | 256 | 88.478466 |
| 128 | Encryption |  2.00 KB | 512 | 95.709320 |
| 128 | Decryption |  2.00 KB | 512 | 95.638088 |
| 128 | Encryption |  2.00 KB | 1024 | 98.746384 |
| 128 | Decryption |  2.00 KB | 1024 | 99.185761 |
| 128 | Encryption |  4.00 KB | 256 | 90.504336 |
| 128 | Decryption |  4.00 KB | 256 | 90.938231 |
| 128 | Encryption |  4.00 KB | 512 | 98.554822 |
| 128 | Decryption |  4.00 KB | 512 | 98.146720 |
| 128 | Encryption |  4.00 KB | 1024 | 102.688008 |
| 128 | Decryption |  4.00 KB | 1024 | 102.599588 |
| 128 | Encryption |  4.00 KB | 2048 | 104.426527 |
| 128 | Decryption |  4.00 KB | 2048 | 104.685915 |
| 128 | Encryption |  8.00 KB | 256 | 88.646916 |
| 128 | Decryption |  8.00 KB | 256 | 89.050435 |
| 128 | Encryption |  8.00 KB | 512 | 96.102649 |
| 128 | Decryption |  8.00 KB | 512 | 96.173163 |
| 128 | Encryption |  8.00 KB | 1024 | 100.289609 |
| 128 | Decryption |  8.00 KB | 1024 | 100.587461 |
| 128 | Encryption |  8.00 KB | 2048 | 102.358017 |
| 128 | Decryption |  8.00 KB | 2048 | 102.168126 |
| 128 | Encryption |  8.00 KB | 4096 | 103.337709 |
| 128 | Decryption |  8.00 KB | 4096 | 103.450263 |
| 128 | Encryption |  16.00 KB | 256 | 88.608712 |
| 128 | Decryption |  16.00 KB | 256 | 88.636875 |
| 128 | Encryption |  16.00 KB | 512 | 95.718232 |
| 128 | Decryption |  16.00 KB | 512 | 95.380759 |
| 128 | Encryption |  16.00 KB | 1024 | 99.586866 |
| 128 | Decryption |  16.00 KB | 1024 | 99.202089 |
| 128 | Encryption |  16.00 KB | 2048 | 101.489567 |
| 128 | Decryption |  16.00 KB | 2048 | 101.286051 |
| 128 | Encryption |  16.00 KB | 4096 | 102.703094 |
| 128 | Decryption |  16.00 KB | 4096 | 102.405000 |
| 128 | Encryption |  16.00 KB | 8192 | 103.200002 |
| 128 | Decryption |  16.00 KB | 8192 | 103.028028 |
| 128 | Encryption |  32.00 KB | 256 | 88.677728 |
| 128 | Decryption |  32.00 KB | 256 | 88.850250 |
| 128 | Encryption |  32.00 KB | 512 | 95.838874 |
| 128 | Decryption |  32.00 KB | 512 | 95.797372 |
| 128 | Encryption |  32.00 KB | 1024 | 99.751614 |
| 128 | Decryption |  32.00 KB | 1024 | 99.666661 |
| 128 | Encryption |  32.00 KB | 2048 | 101.732677 |
| 128 | Decryption |  32.00 KB | 2048 | 101.635057 |
| 128 | Encryption |  32.00 KB | 4096 | 102.754120 |
| 128 | Decryption |  32.00 KB | 4096 | 102.799855 |
| 128 | Encryption |  32.00 KB | 8192 | 103.383251 |
| 128 | Decryption |  32.00 KB | 8192 | 103.310118 |
| 128 | Encryption |  32.00 KB | 16384 | 103.810258 |
| 128 | Decryption |  32.00 KB | 16384 | 103.506325 |


### AES CBC

- Software/Application used : test_dthe_aes_cbc 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| Key Length | operation  | Size | Performance (Mbps) | 
|-------------|------------|------|-------------| 
| 256 | Encryption |  32.00 KB | 88.097863 |
| 256 | Decryption |  32.00 KB | 88.223426 |
| 256 | Encryption |  16.00 KB | 87.829263 |
| 256 | Decryption |  16.00 KB | 87.797493 |
| 256 | Encryption |  8.00 KB | 87.942406 |
| 256 | Decryption |  8.00 KB | 87.526628 |
| 256 | Encryption |  4.00 KB | 88.713214 |
| 256 | Decryption |  4.00 KB | 89.442079 |
| 256 | Encryption |  2.00 KB | 87.466467 |
| 256 | Decryption |  2.00 KB | 87.767510 |
| 256 | Encryption |  1024.00 B | 83.106343 |
| 256 | Decryption |  1024.00 B | 83.681495 |
| 256 | Encryption |  512.00 B | 75.228431 |
| 256 | Decryption |  512.00 B | 75.718643 |
| 128 | Encryption |  32.00 KB | 95.741304 |
| 128 | Decryption |  32.00 KB | 95.606173 |
| 128 | Encryption |  16.00 KB | 95.480638 |
| 128 | Decryption |  16.00 KB | 95.575673 |
| 128 | Encryption |  8.00 KB | 95.197699 |
| 128 | Decryption |  8.00 KB | 95.642973 |
| 128 | Encryption |  4.00 KB | 96.725679 |
| 128 | Decryption |  4.00 KB | 97.247407 |
| 128 | Encryption |  2.00 KB | 94.809328 |
| 128 | Decryption |  2.00 KB | 95.383361 |
| 128 | Encryption |  1024.00 B | 89.910825 |
| 128 | Decryption |  1024.00 B | 90.274946 |
| 128 | Encryption |  512.00 B | 80.737200 |
| 128 | Decryption |  512.00 B | 81.854516 |

### AES CBC

- Software/Application used : test_dthe_aes_cbc_stream 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| Key Length | operation  | Size | Stream Size | Performance (Mbps) | 
|------------|------------|------|-------------|--------------------| 
| 256 | Encryption |  512.00 B | 256 | 64.938565 |
| 256 | Decryption |  512.00 B | 256 | 69.482612 |
| 256 | Encryption |  1024.00 B | 256 | 77.452904 |
| 256 | Decryption |  1024.00 B | 256 | 77.870722 |
| 256 | Encryption |  1024.00 B | 512 | 83.364286 |
| 256 | Decryption |  1024.00 B | 512 | 83.404602 |
| 256 | Encryption |  2.00 KB | 256 | 81.218475 |
| 256 | Decryption |  2.00 KB | 256 | 81.976359 |
| 256 | Encryption |  2.00 KB | 512 | 87.460631 |
| 256 | Decryption |  2.00 KB | 512 | 87.874603 |
| 256 | Encryption |  2.00 KB | 1024 | 91.558859 |
| 256 | Decryption |  2.00 KB | 1024 | 91.572932 |
| 256 | Encryption |  4.00 KB | 256 | 83.418403 |
| 256 | Decryption |  4.00 KB | 256 | 84.190513 |
| 256 | Encryption |  4.00 KB | 512 | 90.667737 |
| 256 | Decryption |  4.00 KB | 512 | 90.778884 |
| 256 | Encryption |  4.00 KB | 1024 | 94.093999 |
| 256 | Decryption |  4.00 KB | 1024 | 94.263851 |
| 256 | Encryption |  4.00 KB | 2048 | 96.185514 |
| 256 | Decryption |  4.00 KB | 2048 | 95.928569 |
| 256 | Encryption |  8.00 KB | 256 | 82.717448 |
| 256 | Decryption |  8.00 KB | 256 | 82.985324 |
| 256 | Encryption |  8.00 KB | 512 | 89.235954 |
| 256 | Decryption |  8.00 KB | 512 | 89.257527 |
| 256 | Encryption |  8.00 KB | 1024 | 92.532625 |
| 256 | Decryption |  8.00 KB | 1024 | 92.617952 |
| 256 | Encryption |  8.00 KB | 2048 | 94.388754 |
| 256 | Decryption |  8.00 KB | 2048 | 94.260462 |
| 256 | Encryption |  8.00 KB | 4096 | 95.108934 |
| 256 | Decryption |  8.00 KB | 4096 | 95.546063 |
| 256 | Encryption |  16.00 KB | 256 | 82.571411 |
| 256 | Decryption |  16.00 KB | 256 | 82.534365 |
| 256 | Encryption |  16.00 KB | 512 | 88.560816 |
| 256 | Decryption |  16.00 KB | 512 | 88.479362 |
| 256 | Encryption |  16.00 KB | 1024 | 91.896999 |
| 256 | Decryption |  16.00 KB | 1024 | 91.802865 |
| 256 | Encryption |  16.00 KB | 2048 | 93.707026 |
| 256 | Decryption |  16.00 KB | 2048 | 93.574399 |
| 256 | Encryption |  16.00 KB | 4096 | 94.649637 |
| 256 | Decryption |  16.00 KB | 4096 | 94.415951 |
| 256 | Encryption |  16.00 KB | 8192 | 95.125673 |
| 256 | Decryption |  16.00 KB | 8192 | 94.811043 |
| 256 | Encryption |  32.00 KB | 256 | 82.667821 |
| 256 | Decryption |  32.00 KB | 256 | 82.871337 |
| 256 | Encryption |  32.00 KB | 512 | 88.804048 |
| 256 | Decryption |  32.00 KB | 512 | 88.781266 |
| 256 | Encryption |  32.00 KB | 1024 | 92.178373 |
| 256 | Decryption |  32.00 KB | 1024 | 92.022003 |
| 256 | Encryption |  32.00 KB | 2048 | 93.998263 |
| 256 | Decryption |  32.00 KB | 2048 | 93.768366 |
| 256 | Encryption |  32.00 KB | 4096 | 94.853668 |
| 256 | Decryption |  32.00 KB | 4096 | 94.702807 |
| 256 | Encryption |  32.00 KB | 8192 | 95.292085 |
| 256 | Decryption |  32.00 KB | 8192 | 95.180244 |
| 256 | Encryption |  32.00 KB | 16384 | 95.582904 |
| 256 | Decryption |  32.00 KB | 16384 | 95.331851 |
| 128 | Encryption |  512.00 B | 256 | 71.175985 |
| 128 | Decryption |  512.00 B | 256 | 73.136327 |
| 128 | Encryption |  1024.00 B | 256 | 81.770768 |
| 128 | Decryption |  1024.00 B | 256 | 83.404602 |
| 128 | Encryption |  1024.00 B | 512 | 89.745837 |
| 128 | Decryption |  1024.00 B | 512 | 89.681975 |
| 128 | Encryption |  2.00 KB | 256 | 87.803963 |
| 128 | Decryption |  2.00 KB | 256 | 88.280619 |
| 128 | Encryption |  2.00 KB | 512 | 95.311227 |
| 128 | Decryption |  2.00 KB | 512 | 94.481287 |
| 128 | Encryption |  2.00 KB | 1024 | 99.005952 |
| 128 | Decryption |  2.00 KB | 1024 | 99.020911 |
| 128 | Encryption |  4.00 KB | 256 | 90.281164 |
| 128 | Decryption |  4.00 KB | 256 | 90.629494 |
| 128 | Encryption |  4.00 KB | 512 | 98.154070 |
| 128 | Decryption |  4.00 KB | 512 | 97.707739 |
| 128 | Encryption |  4.00 KB | 1024 | 102.183658 |
| 128 | Decryption |  4.00 KB | 1024 | 102.016641 |
| 128 | Encryption |  4.00 KB | 2048 | 104.400742 |
| 128 | Decryption |  4.00 KB | 2048 | 104.409059 |
| 128 | Encryption |  8.00 KB | 256 | 88.886176 |
| 128 | Decryption |  8.00 KB | 256 | 89.336005 |
| 128 | Encryption |  8.00 KB | 512 | 96.750311 |
| 128 | Decryption |  8.00 KB | 512 | 96.268169 |
| 128 | Encryption |  8.00 KB | 1024 | 99.870088 |
| 128 | Decryption |  8.00 KB | 1024 | 100.119160 |
| 128 | Encryption |  8.00 KB | 2048 | 102.466043 |
| 128 | Decryption |  8.00 KB | 2048 | 101.998381 |
| 128 | Encryption |  8.00 KB | 4096 | 103.297803 |
| 128 | Decryption |  8.00 KB | 4096 | 103.442507 |
| 128 | Encryption |  16.00 KB | 256 | 88.317350 |
| 128 | Decryption |  16.00 KB | 256 | 88.468314 |
| 128 | Encryption |  16.00 KB | 512 | 95.530220 |
| 128 | Decryption |  16.00 KB | 512 | 95.393427 |
| 128 | Encryption |  16.00 KB | 1024 | 99.408993 |
| 128 | Decryption |  16.00 KB | 1024 | 99.221802 |
| 128 | Encryption |  16.00 KB | 2048 | 101.498212 |
| 128 | Decryption |  16.00 KB | 2048 | 101.227579 |
| 128 | Encryption |  16.00 KB | 4096 | 102.437013 |
| 128 | Decryption |  16.00 KB | 4096 | 102.402800 |
| 128 | Encryption |  16.00 KB | 8192 | 103.212598 |
| 128 | Decryption |  16.00 KB | 8192 | 102.762881 |
| 128 | Encryption |  32.00 KB | 256 | 88.647890 |
| 128 | Decryption |  32.00 KB | 256 | 88.764131 |
| 128 | Encryption |  32.00 KB | 512 | 95.787571 |
| 128 | Decryption |  32.00 KB | 512 | 95.711941 |
| 128 | Encryption |  32.00 KB | 1024 | 99.702294 |
| 128 | Decryption |  32.00 KB | 1024 | 99.609381 |
| 128 | Encryption |  32.00 KB | 2048 | 101.840375 |
| 128 | Decryption |  32.00 KB | 2048 | 101.646979 |
| 128 | Encryption |  32.00 KB | 4096 | 102.917704 |
| 128 | Decryption |  32.00 KB | 4096 | 102.593364 |
| 128 | Encryption |  32.00 KB | 8192 | 103.419551 |
| 128 | Decryption |  32.00 KB | 8192 | 103.226010 |
| 128 | Encryption |  32.00 KB | 16384 | 103.658376 |
| 128 | Decryption |  32.00 KB | 16384 | 103.615048 |

### SHA

- Software/Application used : test_dthe_sha 
- Code Placement            : OCMC 
- Data Placement            : OCMC 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| SHA | Size | Performance (Mbps) | 
|-----|------|-------------| 
| 512 |  32.00 KB | 310.749954 |
| 512 |  16.00 KB | 309.442248 |
| 512 |  8.00 KB | 305.999907 |
| 512 |  4.00 KB | 298.637503 |
| 512 |  2.00 KB | 285.336120 |
| 512 |  1024.00 B | 262.374890 |
| 512 |  512.00 B | 224.931356 |
| 256 |  32.00 KB | 300.071543 |
| 256 |  16.00 KB | 298.961054 |
| 256 |  8.00 KB | 296.147676 |
| 256 |  4.00 KB | 291.102918 |
| 256 |  2.00 KB | 281.234176 |
| 256 |  1024.00 B | 262.648285 |
| 256 |  512.00 B | 233.323839 |
| 384 |  32.00 KB | 310.919496 |
| 384 |  16.00 KB | 309.562835 |
| 384 |  8.00 KB | 304.556544 |
| 384 |  4.00 KB | 298.773649 |
| 384 |  2.00 KB | 285.584800 |
| 384 |  1024.00 B | 262.353883 |
| 384 |  512.00 B | 224.315444 |
| 224 |  32.00 KB | 311.091069 |
| 224 |  16.00 KB | 309.676200 |
| 224 |  8.00 KB | 304.411543 |
| 224 |  4.00 KB | 299.381010 |
| 224 |  2.00 KB | 286.608939 |
| 224 |  1024.00 B | 264.087685 |
| 224 |  512.00 B | 227.523955 |
| 1 |  32.00 KB | 311.432933 |
| 1 |  16.00 KB | 309.504357 |
| 1 |  8.00 KB | 306.071362 |
| 1 |  4.00 KB | 298.800894 |
| 1 |  2.00 KB | 284.765795 |
| 1 |  1024.00 B | 262.353883 |
| 1 |  512.00 B | 224.131327 |

### AES CTR

- Software/Application used : test_dthe_aes_ctr_stream 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| Key Length | operation  | Size | Stream Size | Performance (Mbps) | 
|------------|------------|------|-------------|--------------------| 
| 256 | Encryption |  512.00 B | 256 | 63.808077 |
| 256 | Decryption |  512.00 B | 256 | 69.633219 |
| 256 | Encryption |  1024.00 B | 256 | 75.484911 |
| 256 | Decryption |  1024.00 B | 256 | 77.121137 |
| 256 | Encryption |  1024.00 B | 512 | 82.898199 |
| 256 | Decryption |  1024.00 B | 512 | 83.273189 |
| 256 | Encryption |  2.00 KB | 256 | 81.643433 |
| 256 | Decryption |  2.00 KB | 256 | 82.041010 |
| 256 | Encryption |  2.00 KB | 512 | 88.174908 |
| 256 | Decryption |  2.00 KB | 512 | 87.466467 |
| 256 | Encryption |  2.00 KB | 1024 | 91.523057 |
| 256 | Decryption |  2.00 KB | 1024 | 91.514111 |
| 256 | Encryption |  4.00 KB | 256 | 83.086851 |
| 256 | Decryption |  4.00 KB | 256 | 84.308025 |
| 256 | Encryption |  4.00 KB | 512 | 90.558738 |
| 256 | Decryption |  4.00 KB | 512 | 90.849986 |
| 256 | Encryption |  4.00 KB | 1024 | 94.435679 |
| 256 | Decryption |  4.00 KB | 1024 | 94.102781 |
| 256 | Encryption |  4.00 KB | 2048 | 96.259685 |
| 256 | Decryption |  4.00 KB | 2048 | 95.948933 |
| 256 | Encryption |  8.00 KB | 256 | 83.329837 |
| 256 | Decryption |  8.00 KB | 256 | 82.841089 |
| 256 | Encryption |  8.00 KB | 512 | 88.974269 |
| 256 | Decryption |  8.00 KB | 512 | 89.215606 |
| 256 | Encryption |  8.00 KB | 1024 | 92.608137 |
| 256 | Decryption |  8.00 KB | 1024 | 92.375133 |
| 256 | Encryption |  8.00 KB | 2048 | 94.038642 |
| 256 | Decryption |  8.00 KB | 2048 | 94.195769 |
| 256 | Encryption |  8.00 KB | 4096 | 95.347281 |
| 256 | Decryption |  8.00 KB | 4096 | 94.970764 |
| 256 | Encryption |  16.00 KB | 256 | 82.529818 |
| 256 | Decryption |  16.00 KB | 256 | 82.562439 |
| 256 | Encryption |  16.00 KB | 512 | 88.721021 |
| 256 | Decryption |  16.00 KB | 512 | 88.269917 |
| 256 | Encryption |  16.00 KB | 1024 | 92.022164 |
| 256 | Decryption |  16.00 KB | 1024 | 91.625423 |
| 256 | Encryption |  16.00 KB | 2048 | 93.628040 |
| 256 | Decryption |  16.00 KB | 2048 | 93.498304 |
| 256 | Encryption |  16.00 KB | 4096 | 94.468008 |
| 256 | Decryption |  16.00 KB | 4096 | 94.357837 |
| 256 | Encryption |  16.00 KB | 8192 | 95.074095 |
| 256 | Decryption |  16.00 KB | 8192 | 94.936026 |
| 256 | Encryption |  32.00 KB | 256 | 82.706617 |
| 256 | Decryption |  32.00 KB | 256 | 82.732981 |
| 256 | Encryption |  32.00 KB | 512 | 88.780214 |
| 256 | Decryption |  32.00 KB | 512 | 88.740392 |
| 256 | Encryption |  32.00 KB | 1024 | 92.142004 |
| 256 | Decryption |  32.00 KB | 1024 | 91.983740 |
| 256 | Encryption |  32.00 KB | 2048 | 93.895994 |
| 256 | Decryption |  32.00 KB | 2048 | 93.777087 |
| 256 | Encryption |  32.00 KB | 4096 | 94.860447 |
| 256 | Decryption |  32.00 KB | 4096 | 94.642631 |
| 256 | Encryption |  32.00 KB | 8192 | 95.286110 |
| 256 | Decryption |  32.00 KB | 8192 | 95.169532 |
| 256 | Encryption |  32.00 KB | 16384 | 95.536661 |
| 256 | Decryption |  32.00 KB | 16384 | 95.386312 |
| 128 | Encryption |  512.00 B | 256 | 70.387077 |
| 128 | Decryption |  512.00 B | 256 | 73.254046 |
| 128 | Encryption |  1024.00 B | 256 | 80.582333 |
| 128 | Decryption |  1024.00 B | 256 | 83.129535 |
| 128 | Encryption |  1024.00 B | 512 | 89.400595 |
| 128 | Decryption |  1024.00 B | 512 | 89.454287 |
| 128 | Encryption |  2.00 KB | 256 | 86.742906 |
| 128 | Decryption |  2.00 KB | 256 | 87.194157 |
| 128 | Encryption |  2.00 KB | 512 | 94.872463 |
| 128 | Decryption |  2.00 KB | 512 | 95.034803 |
| 128 | Encryption |  2.00 KB | 1024 | 98.980532 |
| 128 | Decryption |  2.00 KB | 1024 | 98.976047 |
| 128 | Encryption |  4.00 KB | 256 | 89.051948 |
| 128 | Decryption |  4.00 KB | 256 | 89.520882 |
| 128 | Encryption |  4.00 KB | 512 | 97.753647 |
| 128 | Decryption |  4.00 KB | 512 | 98.001421 |
| 128 | Encryption |  4.00 KB | 1024 | 101.833551 |
| 128 | Decryption |  4.00 KB | 1024 | 102.267372 |
| 128 | Encryption |  4.00 KB | 2048 | 104.456487 |
| 128 | Decryption |  4.00 KB | 2048 | 104.222261 |
| 128 | Encryption |  8.00 KB | 256 | 88.517903 |
| 128 | Decryption |  8.00 KB | 256 | 89.134005 |
| 128 | Encryption |  8.00 KB | 512 | 96.074472 |
| 128 | Decryption |  8.00 KB | 512 | 96.347425 |
| 128 | Encryption |  8.00 KB | 1024 | 100.206419 |
| 128 | Decryption |  8.00 KB | 1024 | 99.977117 |
| 128 | Encryption |  8.00 KB | 2048 | 102.256202 |
| 128 | Decryption |  8.00 KB | 2048 | 102.243041 |
| 128 | Encryption |  8.00 KB | 4096 | 103.207925 |
| 128 | Decryption |  8.00 KB | 4096 | 103.122664 |
| 128 | Encryption |  16.00 KB | 256 | 88.354410 |
| 128 | Decryption |  16.00 KB | 256 | 88.367217 |
| 128 | Encryption |  16.00 KB | 512 | 95.498899 |
| 128 | Decryption |  16.00 KB | 512 | 95.269315 |
| 128 | Encryption |  16.00 KB | 1024 | 99.277603 |
| 128 | Decryption |  16.00 KB | 1024 | 99.243213 |
| 128 | Encryption |  16.00 KB | 2048 | 101.392021 |
| 128 | Decryption |  16.00 KB | 2048 | 101.314040 |
| 128 | Encryption |  16.00 KB | 4096 | 102.564263 |
| 128 | Decryption |  16.00 KB | 4096 | 102.127925 |
| 128 | Encryption |  16.00 KB | 8192 | 103.114957 |
| 128 | Decryption |  16.00 KB | 8192 | 102.791088 |
| 128 | Encryption |  32.00 KB | 256 | 88.368557 |
| 128 | Decryption |  32.00 KB | 256 | 88.661907 |
| 128 | Encryption |  32.00 KB | 512 | 95.761765 |
| 128 | Decryption |  32.00 KB | 512 | 95.658330 |
| 128 | Encryption |  32.00 KB | 1024 | 99.643078 |
| 128 | Decryption |  32.00 KB | 1024 | 99.541487 |
| 128 | Encryption |  32.00 KB | 2048 | 101.676942 |
| 128 | Decryption |  32.00 KB | 2048 | 101.649935 |
| 128 | Encryption |  32.00 KB | 4096 | 102.808019 |
| 128 | Decryption |  32.00 KB | 4096 | 102.747777 |
| 128 | Encryption |  32.00 KB | 8192 | 103.300856 |
| 128 | Decryption |  32.00 KB | 8192 | 103.357877 |
| 128 | Encryption |  32.00 KB | 16384 | 103.699689 |
| 128 | Decryption |  32.00 KB | 16384 | 103.529932 |

### AES CTR

- Software/Application used : test_dthe_aes_ctr 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| Key Length | operation  | Size | Performance (Mbps) | 
|-------------|------------|------|-------------| 
| 256 | Encryption |  32.00 KB | 95.693686 |
| 256 | Decryption |  32.00 KB | 95.692987 |
| 256 | Encryption |  16.00 KB | 95.646289 |
| 256 | Decryption |  16.00 KB | 95.364797 |
| 256 | Encryption |  8.00 KB | 94.962507 |
| 256 | Decryption |  8.00 KB | 95.839137 |
| 256 | Encryption |  4.00 KB | 97.179632 |
| 256 | Decryption |  4.00 KB | 97.634229 |
| 256 | Encryption |  2.00 KB | 95.413913 |
| 256 | Decryption |  2.00 KB | 95.873137 |
| 256 | Encryption |  1024.00 B | 90.724846 |
| 256 | Decryption |  1024.00 B | 90.669618 |
| 256 | Encryption |  512.00 B | 82.034849 |
| 256 | Decryption |  512.00 B | 82.055391 |
| 128 | Encryption |  32.00 KB | 103.864551 |
| 128 | Decryption |  32.00 KB | 103.877310 |
| 128 | Encryption |  16.00 KB | 103.292308 |
| 128 | Decryption |  16.00 KB | 103.718768 |
| 128 | Encryption |  8.00 KB | 103.152286 |
| 128 | Decryption |  8.00 KB | 103.988671 |
| 128 | Encryption |  4.00 KB | 105.517719 |
| 128 | Decryption |  4.00 KB | 105.941594 |
| 128 | Encryption |  2.00 KB | 103.170555 |
| 128 | Decryption |  2.00 KB | 103.858893 |
| 128 | Encryption |  1024.00 B | 96.975437 |
| 128 | Decryption |  1024.00 B | 97.911375 |
| 128 | Encryption |  512.00 B | 88.199828 |
| 128 | Decryption |  512.00 B | 88.595685 |

### HMAC SHA

- Software/Application used : test_dthe_hmac_sha 
- Code Placement            : OCMC 
- Data Placement            : OCMC 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| SHA | Size | Performance (Mbps) | 
|-----|------|-------------| 
| 512 |  32.00 KB | 308.312212 |
| 512 |  16.00 KB | 305.034967 |
| 512 |  8.00 KB | 296.898997 |
| 512 |  4.00 KB | 282.202988 |
| 512 |  2.00 KB | 256.822635 |
| 512 |  1024.00 B | 217.756512 |
| 512 |  512.00 B | 166.639544 |
| 256 |  32.00 KB | 298.425022 |
| 256 |  16.00 KB | 295.756755 |
| 256 |  8.00 KB | 289.873278 |
| 256 |  4.00 KB | 277.330625 |
| 256 |  2.00 KB | 260.156405 |
| 256 |  1024.00 B | 228.794861 |
| 256 |  512.00 B | 184.317696 |

### AES CMAC

- Software/Application used : test_athe_aes_cmac 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| Key Length | Size | Performance (Mbps) | 
|------------|------|--------------------| 
| 256 |  32.00 KB | 246.805065 |
| 256 |  16.00 KB | 251.438985 |
| 256 |  8.00 KB | 246.059116 |
| 256 |  4.00 KB | 227.856199 |
| 256 |  2.00 KB | 196.227319 |
| 256 |  1024.00 B | 153.343629 |
| 256 |  512.00 B | 106.770935 |
| 128 |  32.00 KB | 252.530784 |
| 128 |  16.00 KB | 249.220663 |
| 128 |  8.00 KB | 247.060930 |
| 128 |  4.00 KB | 228.627246 |
| 128 |  2.00 KB | 197.451116 |
| 128 |  1024.00 B | 154.887502 |
| 128 |  512.00 B | 108.138077 |

### AES CMAC

- Software/Application used : test_dthe_aes_cmac_stream 
- Code Placement            : OCRAM 
- Data Placement            : OCRAM 
- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB
- CPU with operating speed  : R5F with 400MHZ 
| Key Length | Input Data Size   | Stream Size        | Performance (Mbps) | 
|------------|-------------------|--------------------|--------------------| 
| 256        |      32.00 KB     |        512        |      189.064106      |
| 256        |      32.00 KB     |        1024        |      215.267376      |
| 256        |      32.00 KB     |        2048        |      231.287883      |
| 256        |      32.00 KB     |        4096        |      241.582324      |
| 256        |      32.00 KB     |        8192        |      244.873672      |
| 256        |      32.00 KB     |        16384        |      247.090039      |
| 256        |      16.00 KB     |        512        |      186.948600      |
| 256        |      16.00 KB     |        1024        |      217.747469      |
| 256        |      16.00 KB     |        2048        |      233.843135      |
| 256        |      16.00 KB     |        4096        |      245.188022      |
| 256        |      16.00 KB     |        8192        |      250.039584      |
| 256        |      8.00 KB     |        512        |      185.872910      |
| 256        |      8.00 KB     |        1024        |      212.903645      |
| 256        |      8.00 KB     |        2048        |      229.829914      |
| 256        |      8.00 KB     |        4096        |      238.881700      |
| 256        |      4.00 KB     |        512        |      175.272124      |
| 256        |      4.00 KB     |        1024        |      198.485674      |
| 256        |      4.00 KB     |        2048        |      212.765405      |
| 256        |      2.00 KB     |        512        |      155.313300      |
| 256        |      2.00 KB     |        1024        |      174.121898      |
| 256        |      1024.00 B     |        512        |      126.629826      |
| 128        |      32.00 KB     |        512        |      189.698928      |
| 128        |      32.00 KB     |        1024        |      215.617070      |
| 128        |      32.00 KB     |        2048        |      230.784942      |
| 128        |      32.00 KB     |        4096        |      239.802775      |
| 128        |      32.00 KB     |        8192        |      244.036492      |
| 128        |      32.00 KB     |        16384        |      250.248440      |
| 128        |      16.00 KB     |        512        |      187.897989      |
| 128        |      16.00 KB     |        1024        |      216.186973      |
| 128        |      16.00 KB     |        2048        |      236.201941      |
| 128        |      16.00 KB     |        4096        |      245.458929      |
| 128        |      16.00 KB     |        8192        |      251.396787      |
| 128        |      8.00 KB     |        512        |      186.937268      |
| 128        |      8.00 KB     |        1024        |      212.938233      |
| 128        |      8.00 KB     |        2048        |      229.692976      |
| 128        |      8.00 KB     |        4096        |      239.162842      |
| 128        |      4.00 KB     |        512        |      175.405821      |
| 128        |      4.00 KB     |        1024        |      199.288429      |
| 128        |      4.00 KB     |        2048        |      213.350696      |
| 128        |      2.00 KB     |        512        |      155.767357      |
| 128        |      2.00 KB     |        1024        |      172.986670      |
| 128        |      1024.00 B     |        512        |      127.244486      |

### MATHLIB

### MATHLIB BENCHMARK

- Calculated for the 500 samples taken between 0 and 2 * Pi 
- Trignometric function timings compared between the optimized Mathlib mcusdk implementation and the compiler mathlib version
- The max error for each operation between the optimized Mathlib mcusdk functions and the compiler mathlib version is printed 
Function	| Err		| Max Cycles Mathlib (mcusdk) 	| avg cycles Mathlib (mcusdk) 	| max cycles mathlib (clang) 	| avg cycles mathlib (clang) 	|
----------------|---------------|-----------------------|-----------------------|-----------------------|-----------------------|
sin 		|0.0000007150	| 52			| 52.051998 		| 493			| 276.477997		|
cos  		|0.0000002870	| 65			| 65.082001 		| 497			| 277.644012		|
sincos sin  	|0.0000001790	| 79			| 78.998001 		| 467			| 275.503998		|
sincos cos	|0.0000001900	|			|			|			|			|
asin 		|0.0000003430	| 74			| 74.008003 		| 579			| 428.769989		|
acos 		|0.0000004770	| 76			| 76.000000 		| 818			| 384.003998		|
atan 		|0.0000005360	| 80			| 80.019997 		| 518			| 370.962006		|
atan2 		|0.0000007150	| 117			| 104.646004 		| 860			| 480.273987		|

### Ethernet Performance

For Ethernet performance refer \ref enetlld_performance

### Flash performance Benchmark

#### CPU Read

CPU with operating speed  : R5F with 400MHZ 

| Size(KB) | Time(us) | Throughput(Mbps) |
|----------|----------|------------------|
|        1 |      920 |         8.695652 |
|        2 |     1829 |         8.747950 |
|        4 |     3656 |         8.752735 |
|        8 |     7304 |         8.762322 |
|       16 |    14595 |         8.770127 |
|       32 |    29184 |         8.771930 |
|       64 |    58364 |         8.772531 |
|      128 |   116724 |         8.772832 |
|      256 |   233438 |         8.773207 |
|      512 |   466873 |         8.773264 |

#### DMA Read

CPU with operating speed  : R5F with 400MHZ 

| Size(KB) | Time(us) | Throughput(Mbps) |
|----------|----------|------------------|
|        1 |       73 |       109.589041 |
|        2 |      128 |       125.000000 |
|        4 |      254 |       125.984252 |
|        8 |      494 |       129.554656 |
|       16 |      975 |       131.282051 |
|       32 |     1925 |       132.987013 |
|       64 |     3839 |       133.368065 |
|      128 |     7671 |       133.489767 |
|      256 |    15317 |       133.707645 |
|      512 |    30623 |       133.755674 |