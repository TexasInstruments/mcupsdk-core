# Release Notes 26.01.00.LTS {#RELEASE_NOTES_26_01_00_PAGE}

[TOC]
\attention 1. Also refer to individual module pages for more details on each feature, unsupported features, important usage guidelines.

\attention 2. RPRC image format has been deprecated from 11.00.00 release. Multi Core ELF image format support should be used.(\ref MCELF_LANDING)

\attention 3. The default Stack size is 16KB and Heap size 32 KB for SDK examples. This can be adjusted as per application requirement through Memory Configurator in SysCfg or by updating Linker script in case of standalone applications.

\attention 4. SDK has been updated to support CCS Theia Out of Box from 11.00.00 release. Refer to Compatibility section below for changes w.r.t Eclipse.

\attention 5. For customer migrating from any release before SDK 10.00.00 to 10.00.00 or any release after, "DPL CFG" module has to be added in SysCfg in order to enable interrupts during DPL initialization. This module was added in SysCfg for 10.00.00 release to allow configuring Init time Enable/Disable of interrupts for RTOS applications (Default set to enabled).

\note The examples will show usage of SW modules and APIs on a specific CPU instance and OS combination. \n
      Unless explicitly noted otherwise, the SW modules would work in both FreeRTOS and no-RTOS environment. \n
      Unless explicitly noted otherwise, the SW modules would work on any of the R5F's present on the SOC. \n

## New in this Release

Feature                                                                                      | Module
---------------------------------------------------------------------------------------------|-----------------------------------
ThreadX RTOS support added  | Kernel
OSPI/QSPI NAND Flash support on OSPI interface | Flash/OSPI
SBL QSPI flash examples added for AM261x  | Flash/QSPI
Option to disable FIFO via Sysconfig for a McSPI instance  | McSPI
ICSS-EMAC and ICSS TimeSync driver sources are now at `source/networking/icss_emac_lld/` . Check \ref ICSS_EMAC_SOURCE_PATH_CHANGE &zwj; for the migration guide | Networking
ICSS-EMAC: Added `pruRstIsoStatusParams` field to `ICSS_EMAC_Params` and `ICSS_EMAC_getResetIsolationStatus()` API for PRU reset isolation support. Reset isolation requires firmware support — do not enable unless the PRU firmware explicitly supports it. Supported on AM243x and AM64x only. | Networking
CPSW: Added OOB Example to showcase performance of TSN Features(EST, GPTP)  | Networking
CPSW: zero-copy stats IOCTL implementation   | Networking
CPSW: Add MII Pinmux support in Syscfg   | Networking

# Modules Not tested/supported in this release

-

## Device and Validation Information

SOC    | Supported CPUs  | EVM                                                                          | Host PC
-------|-----------------|------------------------------------------------------------------------------|-----------------------------------------
AM263Px| R5F             | AM263Px ControlCard Rev B    (referred to as am263px-cc in code). \n         | Windows 10 64b or Ubuntu 18.04 64b or MacOS
AM263Px| R5F             | AM263Px LaunchPad  Rev A    (referred to as am263px-lp in code). \n         | Windows 10 64b or Ubuntu 18.04 64b or MacOS


## Dependent Tools and Compiler Information

Tools                   | Supported CPUs | Version
------------------------|----------------|-----------------------
Code Composer Studio    | R5F            | 20.5.0
SysConfig               | R5F            | 1.27.0 build, build 4565
TI ARM CLANG            | R5F            | 4.0.4.LTS
FreeRTOS Kernel         | R5F            | 11.1.0
LwIP                    | R5F            | STABLE-2_2_1_RELEASE
Mbed-TLS                | R5F            | 2.13.1
Uniflash                | R5F            | 9.5.0


## Key Features

### Experimental Features

\attention Features listed below are early versions and should be considered as "experimental".
\attention Users can evaluate the feature, however the feature is not fully tested at TI side.
\attention TI would not support these feature on public e2e.
\attention Experimental features will be enabled with limited examples and SW modules.

Feature                                                                       | Module
------------------------------------------------------------------------------|--------------------------
GUI for UART Uniflash Tool                                                    | Bootloader
Ether-ring Driver Implementation                                              | Networking
Ether-ring Demo with Real Time Traffic Generator and Background LwIP traffic  | Networking
Smart Layout                                                                  | OptiFlash
Etherring demo showcasing the integration of vehicle CAN bus data through a CAN-Ethernet gateway | Networking
Ethernet MDIO with Clause 45 support                                          | Networking

### OS Kernel

OS              | Supported CPUs  | SysConfig Support | Key features tested                                             | Key features not tested / NOT supported
----------------|-----------------|-------------------|-----------------------------------------------------------------|----------------------------------------
FreeRTOS Kernel | R5F             | NA                | Task, Task notification, interrupts, semaphores, mutexs, timers | Task load measurement using FreeRTOS run time statistics APIs. Limited support for ROV features.
FreeRTOS POSIX  | R5F             | NA                | pthread, mqueue, semaphore, clock                               | -
NO RTOS         | R5F             | NA                | See **Driver Porting Layer (DPL)** below                        | -

### Driver Porting Layer (DPL)

Module            | Supported CPUs  | SysConfig Support | OS support       | Key features tested                                           | Key features not tested / NOT supported
------------------|-----------------|-------------------|------------------|---------------------------------------------------------------|----------------------------------------
Cache             | R5F             | YES               | FreeRTOS, NORTOS | Cache write back, invalidate, enable/disable                  | -
Clock             | R5F             | YES               | FreeRTOS, NORTOS | Tick timer at user specified resolution, timeouts and delays  | -
CpuId             | R5F             | NA                | FreeRTOS, NORTOS | Verify Core ID and Cluster ID that application is currently running on    | -
CycleCounter      | R5F             | NA                | FreeRTOS, NORTOS | Measure CPU cycles using CPU specific internal counters       | -
Debug             | R5F             | YES               | FreeRTOS, NORTOS | Logging and assert to any combo of: UART, CCS, shared memory  | -
Heap              | R5F             | NA                | FreeRTOS, NORTOS | Create arbitrary heaps in user defined memory segments        | -
Hwi               | R5F             | YES               | FreeRTOS, NORTOS | Interrupt register, enable/disable/restore, Interrupt prioritization                    | -
MPU               | R5F             | YES               | FreeRTOS, NORTOS | Setup MPU and control access to address space                 | -
Semaphore         | R5F             | NA                | FreeRTOS, NORTOS | Binary, Counting Semaphore, recursive mutexs with timeout     | -
Task              | R5F             | NA                | FreeRTOS         | Create, delete tasks                                          | -
Timer             | R5F             | YES               | FreeRTOS, NORTOS | Configure arbitrary timers                                    | -

### Secondary Bootloader (SBL)

Module     | Supported CPUs  | SysConfig Support | OS support       | Key features tested                                                         | Key features not tested / NOT supported
-----------|-----------------|-------------------|------------------|-----------------------------------------------------------------------------|----------------------------------------------------
Bootloader | R5FSS0-0        | YES               | NORTOS           | Boot modes: OSPI, UART. All R5F's. MCELF, multi-core image format     | -

### SOC Device Drivers

Peripheral   | Supported CPUs | SysConfig Support | DMA Supported                         | Key features tested                                                                                                                                             | Key features not tested / NOT supported
-------------|----------------|-------------------|---------------------------------------|-----------------------------------------------------------------------------------------------------------------------------------------------------------------|---------------------------------------------------
ADC, ADC_R   | R5F            | YES               | Yes. Examples:  adc_soc_continuous_dma, adc_alternate_dma_trigger | Single software triggered conversion, Multiple ADC trigger using PWM, Result read using DMA (normal and alternate triggers), EPWM trip through PPB limit, PPB features, Burst mode, Single and Differential mode, Interrupt with Offset from Aquisition Window, EPWM/ECAP/RTI triggered conversions, Trigger Repeater for Undersampling and Oversampling, Global Force on Multiple ADCs, Internal DAC Loopback to Calibration Channels, Safety Checker and Aggregator, Open Short Detection feature                 | External channel selection
Bootloader   | R5F            | YES               | Yes. DMA enabled for SBL OSPI         | Boot modes: OSPI, UART. All R5F's                                                                                                                               | -
CMPSS        | R5F            | YES               | NA                                    | Asynchronous PWM trip, digital filter, Calibration, Diode Emulation example                                                                                                                             | CMPSS Dac LoopBack feature
CPSW         | R5F            | YES               | No                                    | MAC loopback, PHY loopback, LWIP: Getting IP, Ping, Iperf, Layer 2 MAC, Layer 2 PTP Timestamping and Ethernet CPSW Switch support, TSN stack                      | RMII, MII mode
DAC          | R5F            | YES               | Yes. Example: dac_sine_dma            | Constant voltage, Square wave generation, Sine wave generation with and without DMA, Ramp wave generation, Random Voltage generation                            | -
ECAP         | R5F            | YES               | yes. Example : ecap_edma              | ECAP APWM mode, PWM capture, DMA trigger in both APWM and Capture Modes, ecap signal monitoring example                                                         | -
EDMA         | R5F            | YES               | NA                                    | DMA transfer using interrupt and polling mode, QDMA Transfer, Channel Chaining, PaRAM Linking, Error Handling                                                                   | -
EPWM         | R5F            | YES               | Yes. Example: epwm_dma, epwm_xcmp_dma | Multiple EPWM Sync from Top Module, PWM outputs A and B in up-down count mode, Trip zone, Update PWM using EDMA, Valley switching, High resolution time period adjustment, chopper module features, type5 features           | -
EQEP         | R5F            | YES               | NA                                    | Speed and Position measurement. Frequency Measurement, Speed and Direction Measurement, cw-ccw modes                                                                                                                              | -
FSI          | R5F            | YES               | Yes. Example: fsi_loopback_dma        | RX, TX, polling, interrupt mode, Dma, single lane loopback.                                                                                                     | - FSI Spi Mode
GPIO         | R5F            | YES               | NA                                    | Output, Input and Interrupt functionality                                                                                                                       | -
I2C          | R5F            | YES               | No                                    | Controller mode, basic read/write                                                                                                                               | -
IPC Notify   | R5F            | YES               | NA                                    | Mailbox functionality, IPC between RTOS/NORTOS CPUs                                                                                                             | M4F core
IPC Rpmsg    | R5F            | YES               | NA                                    | RPMessage protocol based IPC                                                                                                                                    | M4F core
LIN          | R5F            | YES               | YES                                   | RX, TX, polling, interrupt, DMA mode.                                                                                                                           | -
MCAN         | R5F            | YES               | No                                    | RX, TX, interrupt and polling mode, Corrupt Message Transmission Prevention, Error Passive state, Bus Off State, Bus Monitoring Mode                            | -
MCSPI        | R5F            | YES               | Yes. Example: mcspi_loopback_dma      | Controller/Peripheral mode, basic read/write, polling, interrupt and DMA mode                                                                                   | -
MDIO         | R5F            | YES               | NA                                    | Register read/write, link status and link interrupt enable API                                                                                                  | -
MMCSD        | R5F            | YES               | NA                                    | MMCSD 4bit, Raw read/write, file IO, eMMC                                                                                                                                      | -
PINMUX       | R5F            | YES               | NA                                    | Tested with multiple peripheral pinmuxes                                                                                                                        | -
PMU          | R5F            | NO                | NA                                    | Tested various PMU events                                                                                                                                       | Counter overflow detection is not enabled
OptiFlash    | R5F            | Yes               | NA                                    | FLC, RL2, RAT functionality, XIP with RL2 enabled, OTFA, FOTA, Optishare, Smart Layout                                                                                                  | -
OSPI         | R5F            | YES               | Yes. Example: ospi_flash_dma          | Read direct, Write indirect, Read/Write commands, DMA for read                                                                                                  | -
RTI          | R5F            | YES               | No                                    | Counter read, timebase selection, comparator setup for Interrupt, DMA requests                                                                                  | Capture feature, fast enabling/disabling of events not tested
RESOLVER     | R5F            | YES               | No                                    | Angle and Speed Calcution. input Band Pass Filter, Manual Phase Gain Correction and Manual Ideal Sample Selection Mode calculation, Non-Rotational Safety Diagnostic features, Dual motor/Single motor redundant sensing                                                                                                | Tuning, Rotational Safety Diagnostic features
SDFM         | R5F            | YES               | yes. Example : sdfm_filter_sync_dmaread | Filter data read from CPU, Filter data read with PWM sync, triggered DMA read from the Filter FIFO, ECAP Clock LoopBack                                                                                                       | -
SOC          | R5F            | YES               | NA                                    | Lock/unlock MMRs, clock enable, set Hz, Xbar configuration, SW Warm Reset, Address Translation                                                                  | -
SPINLOCK     | R5F            | NA                | NA                                    | Lock, unlock HW spinlock                                                                                                                                        | -
UART         | R5F            | YES               | Yes. Example: uart_echo_dma           | Basic read/write at baud rate 115200, polling, interrupt mode                                                                                                   | HW flow control not tested, DMA mode not supported
WATCHDOG     | R5F            | YES               | NA                                    | Reset mode, Interrupt mode                                                                                                                                      | -

### Trigonometric Operations

Peripheral   | Supported CPUs | SysConfig Support | DMA Supported                         | Key features tested                                                                                                                                             | Key features not tested / NOT supported
-------------|----------------|-------------------|---------------------------------------|-----------------------------------------------------------------------------------------------------------------------------------------------------------------|---------------------------------------------------
TMU          | R5F            | NO                | NA                                    | TMU Operations, Pipelining, Contex Save                                                                                                                         | Square Root, Division Operations. more than 1 Interrupt Nesting for the contex save is not Supported.

### Board Device Drivers

Peripheral | Supported CPUs | SysConfig Support | Key features tested                                         | Key features not tested
-----------|----------------|-------------------|-------------------------------------------------------------|------------------------
EEPROM     | R5F            | YES               | Only compiled                                               | -
FLASH      | R5F            | YES               | OSPI Flash                                                  | -
LED        | R5F            | YES               | GPIO                                                        | -
ETHPHY     | R5F            | YES               | Tested with ethercat_slave_beckhoff_ssc_demo example        | -
PMIC       | R5F            | YES               | LDO Voltage control                                         | -
IOEXPANDER | R5F            | YES               | IO configurability                                          | -

### Networking

Module                      | Supported CPUs | SysConfig Support | OS Support  | Key features tested                                                                    | Key features not tested
----------------------------|----------------|-------------------|-------------|----------------------------------------------------------------------------------------|------------------------
Time-Sensitive Networking(gPTP-IEEE 802.1AS) | R5F            | NO                | FreeRTOS    | gPTP IEEE 802.1 AS-2020 compliant gPTP stack, End Nodes and Bridge mode support, YANG data model configuration, IEEE 1722 compliant AVTP Stack  | Multi-Clock Domain
LwIP                                         | R5F            | YES               | FreeRTOS    | TCP/UDP IP networking stack with and without checksum offload enabled, TCP/UDP IP networking stack with server and client functionality, basic Socket APIs, netconn APIs and raw APIs, DHCP, ping, TCP iperf, scatter-gather, DSCP priority mapping                         | Other LwIP features
Ethernet driver (ENET)                       | R5F            | YES               | FreeRTOS    | Ethernet as port using CPSW, MAC loopback and PHY loopback, Layer 2 MAC, Packet Timestamping, CPSW Switch, CPSW EST, interrupt pacing, Policer and Classifier, MDIO Manual Mode, Credit Based Shaper (IEEE 802.1Qav), Strapped PHY (Early Ethernet)  | N/A
ICSS-EMAC                   | R5F            | YES               | FreeRTOS    | Switch and MAC features, Storm Prevention (MAC), Host Statistics, Multicast Filtering  | Promiscuous Mode
Ether-ring Implementation | R5F            | NO                | FreeRTOS    | Duplicate Rejection, Ring termination and Packet Duplication, Latency measurement for different real-time traffic profiles, Performance KPIs | N/A

<!-- Mbed-TLS                    | R5F            | NO                | FreeRTOS    | Tested software cryptography after porting, used mbedTLS with LwIP to implement HTTPS server  | Hardware offloaded cryptography -->

### Safety Diagnostic Library

Module            | Supported CPUs  | SysConfig Support | OS support       | Key features tested                                                                            | Key features not tested / NOT supported
------------------|-----------------|-------------------|------------------|------------------------------------------------------------------------------------------------|----------------------------------------
MCRC              | R5F             | NA                |  NORTOS | Full CPU, Auto CPU Mode and Semi CPU Auto Mode                                                          | -
DCC               | R5F             | NA                |  NORTOS | Single Shot and Continuous modes                                    | -
PBIST             | R5F             | NA                |  NORTOS | Memories supported by MSS PBIST controller.          | -
ESM               | R5F             | NA                |  NORTOS | Tested in combination with RTI, DCC                                        | -
RTI               | R5F             | NA                |  NORTOS | WINDOWSIZE_100_PERCENT, WINDOWSIZE_50_PERCENT ,Latency/Propagation timing error(early)(50% window),Latency/Propagation timing error(late)(50% window)                                     | -
ECC               | R5F             | NA                |  NORTOS | ECC of MSS_L2, R5F TCM, MCAN, VIM, ICSSM, TPTC      | FSS FOTA and OSPI
ECC Bus Safety    | R5F             | NA                |  NORTOS | AHB, AXI, TPTC                           | -
CCM               | R5F             | NA                |  NORTOS | CCM Self Test Mode,Error Forcing Mode and Self Test Error Forcing Mode. TMU and RL2 are also validated                      | -
R5F STC(LBIST), Static Register Read| R5F               | NA                |  NORTOS | STC of R5F, R5F CPU Static Register Read                                 |-
TMU ROM Checksum  | R5F             | NA                |  NORTOS | ROM checksum for TMU                                                                         | -
Time out Gasket(STOG)  | R5F             | NA                |  NORTOS | Timeout gasket feature                    | -
Thermal Monitor(VTM)| R5F             | NA                |  NORTOS | Over, under and thershold temperature interrupts                   | -
Integrated Example  | R5F             | NA                |FreeRTOS | Integrated example with all the SDL modules integrated in to one example.|  ECC for TPTC, ECC Bus Safety and STC.

**Note**: SDL is validated only on ControlCard.

### PRU IO

Module          | Supported CPUs    | SysConfig Support | OS Support        | Key features tested                                                               | Key features not tested
----------------|-------------------|-------------------|-------------------|-----------------------------------------------------------------------------------|-------------------------------------------------
Empty           | PRU               | YES                | Bare Metal        | Empty project to get started with PRU firmware development                        | -


## Fixed Issues

<table>
<tr>
    <th> ID
    <th> Head Line
    <th> Module
    <th> Applicable Releases
    <th> Applicable Devices
    <th> Resolution/Comments
</tr>
<tr>
    <td> MCUSDK-15751
    <td> SBL should enable TCM ECC after TCM init and before loading the APPlication reset vectors
    <td> SDL
    <td> 26.00.00 onwards
    <td> AM263x, AM263Px, AM261x
    <td> Fixed in SBL
</tr>
<tr>
    <td> MCUSDK-15741
    <td> MMR Unlock not used in ICSS and RTI
    <td> SDL
    <td> 26.00.00 onwards
    <td> AM263x, AM263Px, AM261x
    <td> Fixed in Syscfg and test
</tr>
<tr>
    <td> MCUSDK-15706
    <td> CacheP_CACHELINE_ALIGNMENT is incorrectly set to 128
    <td> SDL
    <td> 26.00.00 onwards
    <td> AM263x, AM263Px, AM261x
    <td> Fixed in library
</tr>
<tr>
    <td> PROC_SDL-10008
    <td> AM263Px: Broken out-of-box SBL OSPI in v26.00.00.06
    <td> SDL
    <td> 26.00.00 onwards
    <td> AM263x, AM263Px, AM261x
    <td> Fixed in example
</tr>
<tr>
    <td> PROC_SDL-10014
    <td> PBIST Example fails due to unlock MMR
    <td> SDL
    <td> 26.00.00 onwards
    <td> AM263x, AM263Px, AM261x
    <td> Fixed in examples
</tr>
<tr>
    <td> PROC_SDL-9820
    <td> End of Conversion bit (EOCZ) is not using for reading temperature sensor results in SDL_VTM_getTemp API for AM26x controllers
    <td> SDL
    <td> 26.00.00 onwards
    <td> AM263x, AM263Px, AM261x
    <td> Fixed in library
</tr>
<tr>
    <td> PROC_SDL-9986
    <td> [AM263Px]: SDL_SOC_ECC_AGGR_MAILBOX_ECC_RAM_SIZE incorrectly defined as 524288U (512KB) — correct value is 16384U (16KB) per TRM SPRUJ55D
    <td> SDL
    <td> 10.02.00 onwards
    <td> AM263x
    <td> Fixed in header file
</tr>
<tr>
    <td> PROC_SDL-10274
    <td> Remove sdl_rom_checksum.h from AM26x SDK package
    <td> SDL
    <td> 26.00.00 onwards
    <td> Fixed in installer package script
</tr>
<tr>
    <td> PROC_SDL-10283
    <td> SDL is not unlocked before write CTRL MMR registers
    <td> SDL
    <td> 26.00.00 onwards
    <td> Fixed in code and example
</tr>
<tr>
    <td> PROC_SDL-10276
    <td> AM26x: Altering R5 register values directly in SDL_UTILS_enable_event_bus and SDL_UTILS_enable_cache_event_bus APIs without store and restore creating issues in customer application
    <td> SDL
    <td> 26.00.00 onwards
    <td> Fixed in r5 asm code
</tr>
<tr>
    <td> PROC_SDL-10190
    <td> Fix reverted bug and testcase on SDL_RTI_clearStatus
    <td> SDL
    <td> 26.00.00 onwards
    <td> Fixed in library and test
</tr>
<tr>
    <td> MCUSDK-15576
    <td> I2C Target doesn't work with 0 write size interaction
    <td> I2C
    <td> 26.00.00 onwards
    <td> AM263x, AM263Px, AM261x
    <td> Updated source code
</tr>
<tr>
    <td> PSIRT-276
    <td> Buffer overflow in MCELF Program Header Table parsing due to unvalidated e_phentsize field
    <td> SBL
    <td> 10.00.00 onwards
    <td> AM263x, AM263Px, AM261x
    <td> Added validation of the ELF Program Header entry size (e_phentsize) in Bootloader_parseAndLoadMultiCoreELF to prevent an out-of-bounds write into the PHT buffer
</tr>
<tr>
    <td> MCUSDK-15819
    <td> CPTS: `ENET_TIMESYNC_IOCTL_ADJUST_TIMESTAMP` applies only 1/(tsAddVal+1) of the requested frequency correction
    <td> Networking
    <td> 26.00.00
    <td> AM263x, AM263Px, AM261x
    <td> Updated CPSW_CPTS_IOCTL_SET_GEN, CPSW_CPTS_IOCTL_SET_ESTF IOCTLs to account tsAddVal for PPM Corrections
</tr>
<tr>
    <td> MCUSDK-15827
    <td> Networking: ENET_TIMESYNC_IOCTL_ADJUST_TIMESTAMP IOCTL needs boundary checks
    <td> Networking
    <td> 26.00.00
    <td> AM263x, AM263Px, AM261x
    <td> Updated ENET_TIMESYNC_IOCTL_ADJUST_TIMESTAMP, CPSW_CPTS_IOCTL_SET_GEN, CPSW_CPTS_IOCTL_SET_ESTF IOCTLs to report error in case of out-of-bound adjust values
</tr>
<tr>
    <td> MCUSDK-15981
    <td> Poll Enable Mask generated incorrectly
    <td> Networking
    <td> 26.00.00
    <td> AM263x, AM263Px, AM261x
    <td> Updated logic to generate Poll Enable Mask based on PHY address 
</tr>
<tr>
    <td> MCUSDK-15562
    <td> EEPROM dependency cannot be removed even if MAC address is configured manually
    <td> Networking
    <td> 11.01.00
    <td> AM263x, AM263Px, AM261x
    <td> Remove EEPROM dependency for Manual MAC address assignment mode
</tr>
<tr>
    <td> MCUSDK-15754
    <td> UDP port number in lwip cpsw example
    <td> Networking
    <td> 26.00.00
    <td> AM263x, AM263Px, AM261x
    <td> Corrected the UDP Port number in LWIP CPSW example
</tr>
<tr>
    <td> MCUSDK-15738
    <td> Unable to disable shadow loading for Action Qualifier using sysconfig
    <td> EPWM
    <td> 10.02.00, 11.01.00
    <td> AM261x, AM263Px, AM263x
    <td> Generate EPWM_setActionQualifierShadowLoadMode only when shadow load mode is enabled
</tr>
<tr>
    <td> MCUSDK-15591
    <td> SOC_configureWarmResetSource API needs to be corrected
    <td> SOC
    <td> 11.01.00
    <td> AM261x, AM263Px
    <td> Corrected address being passed to the API
</tr>
<tr>
    <td> MCUSDK-15749
    <td> AM26x: Multicore FreeRTOS project with IPC enabled on all cores crashes
    <td> IPC
    <td> 26.00.00
    <td> AM261x, AM263Px, AM263x
    <td> Updated docs with correct steps to run and debug multicore examples
</tr>
<tr>
    <td> MCUSDK-15337
    <td> AM26x: RTI: Sysconfig does not free up the RTI instance used by clock module
    <td> RTI
    <td> 11.01.00
    <td> AM261x, AM263Px, AM263x
    <td> Workaround provided to free up the RTI instance used by clock module
</tr>
<tr>
    <td> MCUSDK-15386
    <td> AM26x: CPSW ethernet examples have issues with RJ-45 LEDs configuration
    <td> Networking
    <td> 11.01.00
    <td> AM261x, AM263Px, AM263x
    <td> Updated default PHY LED configuration based on schematics
</tr>
<tr>
    <td> MCUSDK-15132
    <td> OSPI: phy tuning failure causing boot fail
    <td> OSPI
    <td> 11.01.00
    <td> AM261x, AM263Px
    <td> Fixed phy tuning failure causing boot fail
</tr>
<tr>
    <td> MCUSDK-15221
    <td> AM26x: Issues with Parsing the MMCSD response register
    <td> MMCSD
    <td> 11.01.00
    <td> AM261x, AM263Px, AM263x
    <td> Fixed parsing of CSD and CID registers in mmcsd_parse.c
</tr>
<tr>
    <td> MCUSDK-15577
    <td> OSPI EDMA copy is not working correctly after STC reset
    <td> OSPI
    <td> 26.00.00
    <td> AM261x, AM263Px, AM263x
    <td> Fixed in driver (soc.c) - Kept isMapAvailable flag uninitialized so it stays in .bss area
</tr>
<tr>
    <td> MCUSDK-15144
    <td> GPMC syscfg data not populated.
    <td> GPMC
    <td> 11.00.00
    <td> AM263Px, AM263x
    <td> Fixed in GPMC Sysconfig
</tr>
<tr>
    <td> MCUSDK-15145
    <td> AM263Px: SBL: SBL over Ethernet example broken
    <td> Networking
    <td> 11.00.00
    <td> AM263Px
    <td> Example fixed
</tr>
<tr>
    <td> MCUSDK-15916
    <td> I2C_transfer() returns success after timeout when enableIntr=true, causing data corruption
    <td> I2C
    <td> 26.00.00
    <td> AM261x, AM263Px, AM263x
    <td> Implemented fix similar to the poll-mode code path
</tr>
<tr>
    <td> MCUSDK-15708
    <td> AM261x: WDT: RCCLK23K and RCCLK10M are marked as unsupported in SOC RCM CLock settings
    <td> SOC
    <td> 26.00.01
    <td> AM261x, AM263Px, AM263x
    <td> Enabled support for RCCLK10M
</tr>
<tr>
    <td> MCUSDK-15261
    <td> VPP_EN bit to be set to 1 after boot to disconnect VDDA18_LDO from Vpp circuit when eFuse is not being programmed
    <td> SBL
    <td> 11.01.00
    <td> AM261x, AM263Px
    <td> Set the VPP_EN bit in all SBLs
</tr>
</table>

## Known Issues
<table>
<tr>
    <th> ID
    <th> Head Line
    <th> Module
    <th> Reported in release
    <th> Workaround
</tr>
<tr>
    <td> MCUSDK-13865
    <td> HRPWM Deadband sfo example has 1ns jitter
    <td> EPWM
    <td> 10.00.00 onwards
    <td> -
</tr>
<tr>
    <td> MCUSDK-13201
    <td> HRPWM waveform not generating (in updwon count) when prescaler is non-zero and HRPE is enabled
    <td> EPWM
    <td> 10.00.01 onwards
    <td> None
</tr>
<tr>
    <td> MCUSDK-13834
    <td> EQEP: EQEP frequency measurement example is not working as expected
    <td> EQEP
    <td> 10.00.01 onwards
    <td> None
</tr>
<tr>
    <td> MCUSDK-14059
    <td> CMPSS DE example has Glitch in PWM output
    <td> CMPSS
    <td> 10.00.01 onwards
    <td> None
</tr>
<tr>
    <td> PINDSW-7715
    <td> Dual EMAC instance not working with both ports together for icss_emac_lwip example
    <td> ICSS-EMAC
    <td> 09.02.00 onwards
    <td> None
</tr>
<tr>
    <td> PINDSW-7746
    <td> Low iperf values in TCP and UDP
    <td> ICSS-EMAC
    <td> 09.02.00 onwards
    <td> None
</tr>
<tr>
    <td> PINDSW-8118
    <td> Enabling DHCP mode in icss_emac_lwip example causes assert
    <td> ICSS-EMAC
    <td> 09.02.00 onwards
    <td> None
</tr>
<tr>
    <td> MCUSDK-12756
    <td> MbedTLS - Timing side channel attack in RSA private operation exposing plaintext.
    <td> Mbed-TLS
    <td> 08.06.00 onwards
    <td> None
</tr>
<tr>
    <td> MCUSDK-14898
    <td> SDL apps fails on other than RFSS0-0 with SBL
    <td> SBL, SDL
    <td> 11.00.00 onwards
    <td> This because SBL brings the RFSS1-0 out of reset before the SBL UART prints gets flushed. This will be fixed in next release. As a workaround the application in R5FSS1-0 can delay the start of application till SBL UART prints gets completed.
</tr>
<tr>
    <td> PROC_SDL-10004
    <td> ECC Injection example for TPTC memory is not working on latest released MCU PLUS SDK
    <td> SDL
    <td> 26.00.00 onwards
    <td> Example not working in SBL and Use CCS testing.
</tr>
<tr>
    <td> PROC_SDL-9596
    <td> SEC and DED failure in ecc_bus_safety example and function test
    <td> SDL
    <td> 11.01.00 onwards
    <td> For AXI_RD_SEC nodes can test in specific core.
</tr>
<tr>
    <td> PROC_SDL-9617
    <td> AXI_S SEC and DED failure
    <td> SDL
    <td> 11.01.00 onwards
    <td> For AXI_S node, use CCS to test.
</tr>
<tr>
    <td> PROC_SDL-8787
    <td> ECC TPTC and STC examples are not supported in SDL integrated example.
    <td> SDL
    <td> 10.01.00 onwards
    <td> Use standalone examples and for STC use sbl_null with syscfg enabled
</tr>
<tr>
    <td> PROC_SDL-8857
    <td> SDL integrated example does not support ECC Bus Safety.
    <td> SDL
    <td> 10.01.00 onwards
    <td> Use standalone example.
</tr>
<tr>
    <td> PROC_SDL-9163
    <td> ECC Aggregators FSS FOTA and OSPI
    <td> SDL
    <td> 10.02.00 onwards
    <td> None
</tr>
<tr>
    <td> PROC_SDL-9129
    <td> VTM_TI diag failure
    <td> SDL
    <td> 10.02.00 onwards
    <td> None
</tr>
<tr>
    <td> PROC_SDL-9131
    <td> CLK-T1 MSS_DCCC and DCCA diag failure
    <td> SDL
    <td> 10.02.00 onwards
    <td> None
</tr>
<tr>
    <td> PROC_SDL-9517
    <td> Wrong key is configuring for CCMSelfTestErrorForce test in CCM example
    <td> SDL
    <td> 11.01.00 onwards
    <td> None
</tr>
<tr>
    <td> PROC_SDL-10277
    <td> ECC EDMA Example not run in SBL
    <td> SDL
    <td> 26.00.00 onwards
    <td> None
</tr>
<tr>
    <td> PROC_SDL-10284
    <td> AM263Px SDL_TEST_CCMSelftestPolarityInvert test fail
    <td> SDL
    <td> 26.00.00 onwards
    <td> None
</tr>
<tr>
    <td> MCUSDK-13652
    <td> Readelf throws warning while parsing RS note
    <td> SBL, QSPI
    <td> 10.00.00 onwards
    <td> -
</tr>
<tr>
    <td> MCUSDK-14582
    <td> Flash: Incorrect flash name after Loading Flash JSON
    <td> OSPI
    <td> 10.00.00 onwards
    <td> -
</tr>
<tr>
    <td> MCUSDK-14647
    <td> All CANFD standard ID conigurations are not exposed in SysCfg
    <td> CAN
    <td> 10.02.00 onwards
    <td> Configure Config type, ID's,etc in application
</tr>
<tr>
    <td> MCUSDK-14714
    <td> Bufnum of 6 and 12 will cause the vring indexes to get corrupted
    <td> IPC
    <td> 10.00.00 onwards
    <td> Use other VRING buffer numbers.
</tr>
<tr>
    <td> MCUSDK-14879
    <td> Potential system hang issue due to priority mask based critical sections.
    <td> FreeRTOS
    <td> 10.00.00 onwards
    <td> Not to use Priority mask based critical sections (Disabled by default in SDK).
</tr>
<tr>
    <td> MCUSDK-14893
    <td> Sub projects under system projects cannot be changed in CCS Theia
    <td> CCS
    <td> 11.00.00 onwards
    <td> -
</tr>
<tr>
    <td> MCUSDK-14819
    <td> Ram is getting erased/overwritten once warm reset is done in application
    <td> SBL
    <td> 11.00.00 onwards
    <td> -
</tr>
<tr>
    <td> MCUSDK-14851
    <td> Few parameters are incorrect in JEDEC table from ospi diag example
    <td> OSPI
    <td> 11.00.00 onwards
    <td> Refer flash datasheet and update
</tr>
<tr>
    <td> MCUSDK-14895
    <td> UART LLD Rx error checking logic checks if all errors exist at once
    <td> UART
    <td> 10.00.00 onwards
    <td> -
</tr>
<tr>
    <td> MCUSDK-14941
    <td> McSPI: Non Multiple's of FIFO cannot be transferred in DMA mode
    <td> McSPI
    <td> 10.00.00 onwards
    <td> Use FIFO Trigger level of 1.
</tr>
<tr>
    <td> MCUSDK-14936
    <td> Uniflash unable to connect to target in OSPI boot mode
    <td> Uniflash
    <td> 10.01.00 onwards
    <td> -
</tr>
<tr>
    <td> MCUSDK-14914
    <td> Unable to add UART communication port to target configuration in Theia
    <td> Real Time Debug
    <td> 10.02.00 onwards
    <td> Use the CCXML file from CCS eclipse after updating to correct COM port.
</tr>
<tr>
    <td> MCUSDK-14644
    <td> EST Timestamp verification is failing after link down event
    <td> Networking
    <td> 11.00.00 onwards
    <td> Re-apply the EST configuration post link-up
</tr>
<tr>
    <td> MCUSDK-15963
    <td> MCSPI LLD driver generates redundant TX_EMPTY interrupt during single transfer
    <td> McSPI
    <td> 26.01.00 onwards
    <td> Disable FIFO in the driver/SysConfig. This results in one interrupt per word (no buffering), but eliminates the initial TXx_EMPTY burst. Or Use DMA mode (MCSPI_lld_readWriteDma()) to offload data movement and bypass the interrupt-driven FIFO filling.
</tr>
<tr>
    <td> MCUSDK-15953
    <td> AllSoc: Libraries Don't Build When DebugP_ASSERT_ENABLED is 0
    <td> Build
    <td> 26.00.00 onwards
    <td> None
</tr>
<tr>
    <td> PINDSW-11658
    <td> Klocwork issue on icss_emac_lld. Refer MCU_PLUS_SDK_AM263PX_SA_Report.html for details.
    <td> ICSS-EMAC
    <td> 26.01.00 onwards
    <td> None
</tr>
<tr>
    <td> MCUSDK-16011
    <td> Klocwork issues on ENET TSN-STACK. Refer MCU_PLUS_SDK_AM263PX_SA_Report.html for details.
    <td> Networking
    <td> 26.01.00 onwards
    <td> None
</tr>
</table>

## Errata
<table>
<tr>
    <th> ID
    <th> Head Line
    <th> Module
    <th> SDK Status
</tr>
<tr>
    <td> i2189
    <td> OSPI: Controller PHY Tuning Algorithm
    <td> OSPI
    <td> Implemented
</tr>
<tr>
    <td> i2311
    <td> USART: Spurious DMA Interrupts
    <td> UART
    <td> Implemented
</tr>
<tr>
    <td> i2324
    <td> No synchronizer present between GCM and GCD status signals
    <td> Common
    <td> Implemented
</tr>
<tr>
    <td> i2345
    <td> CPSW: Ethernet Packet corruption occurs if CPDMA fetches a packet which spans across memory banks
    <td> CPSW
    <td> Implemented
</tr>
<tr>
    <td> i2351
    <td> OSPI: Controller does not support Continuous Read mode with NAND Flash
    <td> OSPI
    <td> Implemented
</tr>
<tr>
    <td> i2354
    <td> SDFM: Two Back-to-Back Writes to SDCPARMx Register Bit Fields CEVT1SEL, CEVT2SEL, and HZEN Within Three SD-Modulator Clock Cycles can Corrupt SDFM State Machine, Resulting in Spurious Comparator Events
    <td> SDFM
    <td> Open
</tr>
<tr>
    <td> i2356
    <td> ADC: Interrupts may Stop if INTxCONT (Continue-to-Interrupt Mode) is not Set
    <td> ADC
    <td> Implemented
</tr>
<tr>
    <td> i2375
    <td> SDFM: SDFM module event flags (SDIFLG.FLTx_FLG_CEVTx) do not get set again if the comparator event is still active and digital filter path (using SDCOMPxCTL.CEVTxDIGFILTSEL) is being selected
    <td> SDFM
    <td> Open
</tr>
<tr>
    <td> i2383
    <td> OSPI: 2-byte address is not supported in PHY DDR mode
    <td> OSPI
    <td> Implemented
</tr>
<tr>
    <td> i2401
    <td> CPSW: Host Timestamps Cause CPSW Port to Lock up
    <td> CPSW
    <td> Open
</tr>
<tr>
    <td> i2404
    <td> Race condition in mailbox registers resulting in events miss
    <td> IPC, Mailbox
    <td> Implemented
</tr>
<tr>
    <td> i2405
    <td> CONTROLSS: Race condition OUTPUT_XBAR and PWM_XBAR resulting in event miss
    <td> Crossbar
    <td> Open
</tr>
<tr>
    <td> i2485
    <td> AM263PX: TMU: TCM Memory Corruption on R5SS0_CORE1 and R5SS1_CORE1 when writing to TMU Registers
    <td> TMU
    <td> Implemented a workaround \ref TMU_TCMA_ERRATA <br> Workaround: Do not use initial bytes (0x40-0x3A0) of ATCM from CPU1 allocation. Initial bytes (0x40-0x3A0 => 868 bytes) of CORE1 TCM are blocked using linker command settings of multi-core application/examples. <br> Refer \ref EXAMPLES_DRIVERS_TMU_CORES_SUPPORT
</tr>
<tr>
    <td> i2427
    <td> SDL: RAM SEC can cause spurious RAM writes resulting in L2 and MBOX memory corruption
    <td> ECC
    <td> Workaround added as an example in examples/sdl/ecc/
</tr>
<tr>
    <td> i2499
    <td> SDL: Incorrect data returned to master on single error detection during burst read
    <td> ECC
    <td> Workaround added as an example in examples/sdl/ecc/
</tr>
</table>

## Limitations
<table>
<tr>
    <th> ID
    <th> Head Line
    <th> Module
    <th> Reported in release
    <th> Workaround
</tr>
<tr>
    <td> MCUSDK-13630
    <td> Cache should not be enabled at last 32B L2 Bank boundary
    <td> Cache
    <td> 10.01.00
    <td> Create MPU configurations for last 32B of each L2 Bank with Non Cached attribute
</tr>
</table>

## Release Types

AM26xx SDK releases follow a tiered support model with three release types: Early Adopter (EA), Short Term Support (STS), and Long Term Support (LTS). Each release type serves different customer needs and provides varying levels of support, quality assurance, and maintenance.

### How to Identify Release Type

The release type for each AM26xx SDK release can be identified through the following methods:

Release Notes Introduction Section: Every release note’s Introduction section will specify the release type (EA, STS, or LTS) for that particular release.

### EA (Early Adopter)

Early Adopter releases are intended for customers who want early access to new features and capabilities before they are fully validated. These releases allow customers to evaluate new functionality and provide feedback during the development cycle.

Example Use Cases:
- Early evaluation of new features
- Proof-of-concept development
- Providing feedback to the development team
- Planning for future integration

### STS (Short Term Support)

Short Term Support releases provide a stable platform with validated features suitable for development and integration activities. These releases offer improved quality assurance compared to EA releases but are not intended for production deployment.

Example Use Cases:
- Development and integration activities
- System validation and testing
- Pre-production evaluation
- Feature completeness verification

### LTS (Long Term Support)

Long Term Support releases are production-ready releases that provide the highest level of quality assurance, safety certification support, and long-term maintenance. These releases are recommended for production deployment in automotive and safety-critical applications.

Example Use Cases:
- Production deployment
- Safety-critical applications
- Automotive production systems
- Applications requiring long-term stability and support

### Release Type Comparison

<table>
<tr>
  <th style="text-align: left;">Topic</th>
  <th style="text-align: left;">EA (Early Adopter)</th>
  <th style="text-align: left;">STS (Short Term Support)</th>
  <th style="text-align: left;">LTS (Long Term Support)</th>
</tr>
<tr>
  <td>Quality</td>
  <td>Baseline Quality</td>
  <td>Baseline Quality (new features)</td>
  <td>Functional Safety (if applicable)</td>
</tr>
<tr>
  <td>Testing</td>
  <td>Best Effort</td>
  <td>>95% pass</td>
  <td>>95% pass</td>
</tr>
<tr>
  <td>Safety CSP</td>
  <td>NA</td>
  <td>NA</td>
  <td>Yes (if FSQ)</td>
</tr>
<tr>
  <td>Safety Certification</td>
  <td>NA</td>
  <td>NA</td>
  <td>Yes (Internal / External)</td>
</tr>
<tr>
  <td>Maintenance</td>
  <td>No</td>
  <td>No</td>
  <td>Will maintain until next LTS release</td>
</tr>
<tr>
  <td>Bug Fix / Patch Release</td>
  <td>No</td>
  <td>Bugs that are prioritized will be fixed in the next release; no backporting to STS releases</td>
  <td>Bug fixes on the LTS maintenance branch will be prioritized based on the severity of the bug</td>
</tr>
<tr>
  <td>Feature Addition</td>
  <td>Yes</td>
  <td>Yes</td>
  <td>New features will be added in an LTS release, but post LTS release, new features will not be backported to the LTS maintenance branch</td>
</tr>
<tr>
  <td>Production Ready</td>
  <td>No</td>
  <td>Not recommended for Production</td>
  <td>Recommended for Production</td>
</tr>
</table>

## CI/CD Strategy

AM26xx SDK is also available on GitHub.
- AM263X - https://github.com/TexasInstruments/mcu_plus_sdk_am263x/
- AM263PX - https://github.com/TexasInstruments/mcu_plus_sdk_am263px/
- AM261X - https://github.com/TexasInstruments/mcu_plus_sdk_am261x/

These GitHub repositories provide early access to the latest features, fixes, and improvements as they are developed.

Disclaimer: The GitHub repositories contains software that is not fully tested and may include bugs, errors, or defects that could cause system instability or unexpected behavior. Always review and validate code before use in any application.

Official releases are published under the Releases section of the GitHub repository. These correspond to the versioned releases documented in these release notes and have undergone the quality and testing criteria.

## Software Bill of Materials

<table>
    <tr>
        <th style="text-align: left;">Component Type</th>
        <th style="text-align: left;">Component Name</th>
        <th style="text-align: left;">Production or Reference</th>
        <th style="text-align: left;">Process Compliance</th>
        <th style="text-align: left;">Certification</th>
        <th style="text-align: left;">Distribution</th>
    </tr>
    <tr>
        <td>Tools</td>
        <td>${SDK_INSTALL_PATH}/tools/*</td>
        <td>Reference</td>
        <td>Demo Quality</td>
        <td>No</td>
        <td>github</td>
    <tr>
        <td>Documentation</td>
        <td>${SDK_INSTALL_PATH}/docs/*</td>
        <td>Reference</td>
        <td>Baseline Quality</td>
        <td>No</td>
        <td>github</td>
    <tr>
        <td>Source</td>
        <td>${SDK_INSTALL_PATH}/source/*</td>
        <td>Production</td>
        <td>Baseline Quality</td>
        <td>No</td>
        <td>github</td>
    <tr>
        <td>Examples</td>
        <td>${SDK_INSTALL_PATH}/examples/*</td>
        <td>Reference</td>
        <td>Demo Quality</td>
        <td>No</td>
        <td>github</td>
</table>

## Upgrade and Compatibility Information

This section lists changes which could affect user applications developed using older SDK versions.
Read this carefully to see if you need to do any changes in your existing application when migrating to this SDK version relative to
previous SDK version. Also refer to older SDK version release notes to see changes in earlier SDKs.

The below table captures the list of migration document sections when migrating from one version to another.
The migration for a particular module will be applicable, if you are migrating from older version listed to
newer version listed on the table below.

Module       | Migration guide                              | Older version  | Newer version
-------------|----------------------------------------------|----------------| -----------------
ICSS-EMAC    |  \ref ICSS_EMAC_SOURCE_PATH_CHANGE    &zwj;      |   <= 25.02.00  | >= 26.01.00

### How to run FOTA examples on AM263PX-SIP board

One difference between AM263PX-SIP and AM263PX is the in package flash. In SIP board, flash is of Non-RWW in nature whereas, it is of RWW in other case.
Example \ref EXAMPLES_FLSOPSKD_BENCHMARK is made to work out of box for AM263PX board but need some manual changes to make it work on AM263PX-SIP board.
Here, to make this example with AM263PX-SIP board, please remove the <code> RUN_XIP_IN_PARALLEL </code> macro.

### Compiling examples in MacOS machines

Currently the gmac library packaged within SDK is compiled using gcc darwin23.6.0 on Apple MAC.
To build SDK examples on a different toolchain, recompile the gmac library by using these steps:

\code
    $ cd {SDK_PATH}/tools/boot/multicore-elf/c_modules/gmac
    $ make all
\endcode

- A new library will be created inside mac/dist.
- Rename this file to "gmac.arm64-apple-darwin.darwin.dylib".

### RPRC Image format is Deprecated and Corresponding SBL's are also removed from SDK

RPRC image format is no longer supported and MCELF will be the only file format. Older SBL's and
Cfg files which mapped to RPRC format are removed and replaced with MCELF variants.
Below is the list of updated SBL's and Cfg files:

<table>
<tr>
    <th> Deprecated SBL + CFG File
    <th> Supported SBL + CFG File
</tr>
<tr>
    <td> SBL QSPI (default_sbl_qspi.cfg)
    <td> SBL QSPI MULTICORE ELF (mcelf_sbl_qspi.cfg)
</tr>
<tr>
    <td> SBL UART
    <td> SBL UART MULTICORE ELF
</tr>
<tr>
    <td> SBL SD (default_sbl_sd.cfg)
    <td> SBL SD MULTICORE ELF (mcelf_sbl_sd.cfg)
</tr>
<tr>
    <td> SBL CAN (default_sbl_can.cfg)
    <td> SBL CAN MULTICORE ELF (mcelf_sbl_can.cfg)
</tr>
<tr>
    <td> SBL CAN UNIFLASH (default_sbl_can_uniflash.cfg, default_sbl_can_uniflash_app.cfg)
    <td> SBL CAN UNIFLASH MULTICORE ELF (mcelf_sbl_can_uniflash.cfg, mcelf_sbl_can_uniflash_app.cfg)
</tr>
</table>

Please refer to the updated SDK example makefiles for Infra changes.

### Flash Reset moved to SysCfg

Earlier, flash reset was done in board.c file within application which is now moved
to SysCfg. If Flash reset logic needs to be added, please enable "Enable Flash Reset API"
configurable in Flash module. This is by enabled out of box for all SDK Flash examples.
For custom flash, define the flash reset API in application and add the API name to
"Flash Reset Function" configurable.

### Module clock configuration through Clock Tree

Previously our SDK had a mix of hardcoded clock configurations and limited configuration flexibility through sysconfig for the modules.
With Clocktree, we now have a clear view of the entire clock tree with configurable components like PLL, DPLL, muxes, dividers added with validity checks.
Earlier, the Input clock source and frequency for any module was configured through the module view in SysCfg. From now, this has to be done through clocktree.

Please refer to \ref CLOCKTREE for more details.

### Migrating back from CCS Theia to CCS Eclipse

SDK was supporting CCS Eclipse until this release and now been migrated to support CCS Theia Out of Box. Below sections describe how to update the applications for Eclipse if needed.

#### Importing and Building in Eclipse

CCS Projectspec files are same for both Theia and Eclipse. Hence, no update is needed to import and build an SDK application on Eclipse.

#### CCS SBL Loading

JS Script for SBL loading on eclipse is updated to "load_sbl_eclipse.js". Please refer to \ref TOOLS_CCS for more details.

### Migrating examples to 11.00.00 from older versions

\cond !SOC_AM64X
\note Images are shown for AM64x. It is application for @VAR_SOC_NAME as well.
\endcond

#### Makefile Changes
##### Library Name change on makefile and CCS projects
From 11.00.00 SDK all the libraries are built separately for OS. There are separate libraries available for NoRTOS and FreeROTS.
So the makefiles needs to be updated accordingly. Please refer the sample changes on the makefile below. These changes are not applicbale for the
librarries which were already built separately for NoRTOS/FreeRTOS like kernel libraries.

For NoRTOS/baremetal,

\imageStyle{example_migration1.png,width:40%}
\image html example_migration1.png "Library name change for NoRTOS example"

For FreeRTOS,

\imageStyle{example_migration2.png,width:40%}
\image html example_migration2.png "Library name change for FreeRTOS example"

similar change can be done on the CCS project as well

##### OS define on makefile and CCS projects
Additional macro OS_NORTOS or OS_FREERTOS should be defined on the makefile or CC project based on the OS of the project.

For NoRTOS/baremetal,

\imageStyle{example_migration3.png,width:20%}
\image html example_migration3.png "OS Macro addition for NoRTOS example"

For FreeRTOS,

\imageStyle{example_migration4.png,width:20%}
\image html example_migration4.png "OS Macro addition for FreeRTOS example"

### SDL PBIST Self test
VIM Memory groups are added to PBIST self test from this release. Because of this change, Self test (SDL_PBIST_selfTest) API has to be called in polling mode only and interrupt mode is not supported.

### SDL STC Configuration
faultInsert and stcDiagnostic are removed from SDL_STC_Config structure as unused in SDL library.

### SDL Handler API name update
Handler API names are added prefix with "SDL_". For example, undefInstructionExptnHandler changed to SDL_undefInstructionExptnHandler.

### SDL MMR Control
Added unlock and lock APIs before write CTRL MMRs like MSS_CTRL and MSS_RCM.

### Compiler Options

<table>
<tr>
    <th> Module
    <th> Affected API
    <th> Change
    <th> Additional Remarks
</tr>
<tr>
    <th> -
    <th> -
    <th> -
    <th> -
</tr>
</table>

### SOC Device Drivers

<table>
<tr>
    <th> Module
    <th> Affected API
    <th> Change
    <th> Additional Remarks
</tr>
<tr>
    <th> -
    <th> -
    <th> -
    <th> -
</tr>
</table>

### Ethernet and Networking

<table>
<tr>
    <th> Module
    <th> Affected API
    <th> Change
    <th> Additional Remarks
</tr>
<tr>
    <th> -
    <th> -
    <th> -
    <th> -
</tr>
</table>
