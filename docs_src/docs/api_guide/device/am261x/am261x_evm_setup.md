#  EVM Setup {#EVM_SETUP_PAGE}

[TOC]

## EVM Overview

  \imageStyle{am261x_lp_overview.png,width:50%}
  \image html am261x_lp_overview.png "@VAR_LP_BOARD_NAME"

### AM261X-LP

## Cable Connections {#EVM_CABLES}

Important cable connections, ports and switches.

### AM261X-LP

- Bootmode selection

  \imageStyle{am261x_lp_bootswitch.png,width:20%}
  \image html am261x_lp_bootswitch.png "@VAR_LP_BOARD_NAME bootmode"

## Setup UART Terminal {#CCS_UART_TERMINAL}

###AM261X-LP
- Many examples use a standard UART terminal to log the output from the examples.
  You can use any UART terminal program for the same. Below steps show how to setup
  the UART terminal from CCS.

- First identify the UART port as enumerated on the host machine.

  - Make sure that the EVM and UART cable connected as shown in \ref EVM_CABLES

  - In windows, you can use the "Device Manager" to see the detected UART ports
    - Search "Device Manager" in Windows Search Box in the Windows taskbar.

  - If dont see any USB serial ports listed in "Device Manager" under "Ports (COM & LPT)",
    then make sure you have installed the UART to USB driver from FTDI, https://www.ftdichip.com/FTDrivers.htm.

    \imageStyle{ccs_uart_identify.png,width:30%}
    \image html ccs_uart_identify.png "Identify UART Port in Windows Device Manager"

- In CCS, goto "View > Terminal"

    \imageStyle{ccs_uart_00.png,width:20%}
    \image html ccs_uart_00.png "UART Terminal Menu"

- Open a new UART terminal

    \imageStyle{ccs_uart_01.png,width:50%}
    \image html ccs_uart_01.png "Open New UART Terminal"

- Select the UART port, keep other options to default, i.e 115200 baud rate - 8 data bits - No parity - 1 stop bit,

  - We use this serial port, as seen in the device manager, for below in the SDK
    - Flashing application via UART
    - Booting application via UART
    - Console output for examples

      \imageStyle{ccs_uart_02.png,width:25%}
      \image html ccs_uart_02.png "Connect to UART port"

  - In this screenshot this happens to be COM5/COM11 however on your machine this could be different.
    One tip to make sure there is no mistake in identifying the UART port is to disconnect all other UART to USB devices other than this EVM before checking in device manager.

## Additional Details

### BOOT MODE

#### OSPI BOOT MODE  {#BOOTMODE_OSPI}

This mode is used to boot flashed applications via EVM flash like OSPI flash.

##### AM261X-LP

\code
BOOTMODE [ 1 : 4 ] (SW1) = 1100
\endcode

  \imageStyle{am261x_lp_boot_pins_ospi.png,width:30%}
  \image html am261x_lp_boot_pins_ospi.png "OSPI BOOT MODE"

##### AM261X-SOM

\code
BOOTMODE [ 1 : 4 ] (SW1) = 1100
\endcode

  \imageStyle{am261x_som_boot_pins_ospi.png,width:25%}
  \image html am261x_som_boot_pins_ospi.png "OSPI BOOT MODE"

\cond SOC_AM261X

#### OSPI 8S BOOT MODE  {#BOOTMODE_OSPI_8S}


This boot mode must be used when booting with the **GigaDevice GD25LX256** OSPI flash on AM261x-LP.

\note **Limitation:** The ROM bootloader does not correctly configure the GD25LX256 flash in
the standard xSPI (8D-8D-8D) boot mode. As a workaround, use this 8S functional boot mode
instead. The SBL will take over and reconfigure the flash in 8D-8D-8D protocol before loading
the application. See \ref CUSTOM_FLASH_SUPPORT_GUIDE for the required SysConfig settings when
using the GigaDevice flash.

##### AM261X-LP

\code
BOOTMODE [ 1 : 4 ] (SW1) = 0011
\endcode

  \imageStyle{am261x_lp_boot_pins_ospi_8s.png,width:30%}
  \image html am261x_lp_boot_pins_ospi_8s.png "OSPI 8S BOOT MODE (GigaDevice GD25LX256)"

\endcond

#### UART BOOT MODE  {#BOOTMODE_UART}

This mode is used to flash files to the EVM flash via UART. It can also be used to boot applications via UART.

##### AM261X-LP

\code
BOOTMODE [ 1 : 4 ] (SW1) = 0111
\endcode

  \imageStyle{am261x_lp_boot_pins_uart_mode.png,width:30%}
  \image html am261x_lp_boot_pins_uart_mode.png "UART BOOT MODE"

##### AM261X-SOM

\code
BOOTMODE [ 1 : 4 ] (SW1) = 1000
\endcode

  \imageStyle{am261x_som_boot_pins_uart_mode.png,width:25%}
  \image html am261x_som_boot_pins_uart_mode.png "UART BOOT MODE"

#### DEVBOOT MODE  {#BOOTMODE_NOBOOT}

This mode is used in CCS.

##### AM261X-LP

\code
BOOTMODE [ 1 : 4 ] (SW1) = 0010
\endcode

  \imageStyle{am261x_lp_boot_pins_noboot_mode.png,width:30%}
  \image html am261x_lp_boot_pins_noboot_mode.png "NO BOOT MODE"

##### AM261X-SOM

\code
BOOTMODE [ 1 : 4 ] (SW1) = 1101
\endcode

  \imageStyle{am261x_som_boot_pins_noboot_mode.png,width:25%}
  \image html am261x_som_boot_pins_noboot_mode.png "NO BOOT MODE"

#### DFU BOOT MODE  {#BOOTMODE_DFU}

This mode is used with DFU bootloader and DFU Uniflash.

##### AM261X-LP

\code
BOOTMODE [ 1 : 4 ] (SW1) = 1000
\endcode

  \imageStyle{am261x_lp_boot_pins_dfu_mode.png,width:30%}
  \image html am261x_lp_boot_pins_dfu_mode.png "DFU BOOT MODE"

##### AM261X-SOM

\code
BOOTMODE [ 1 : 4 ] (SW1) = 0111
\endcode

  \imageStyle{am261x_som_boot_pins_dfu_mode.png,width:25%}
  \image html am261x_som_boot_pins_dfu_mode.png "DFU BOOT MODE"
