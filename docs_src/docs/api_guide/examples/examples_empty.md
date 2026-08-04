#  Empty Project {#EXAMPLES_EMPTY}

[TOC]

# Introduction

This is an empty project provided for all cores present in the device.
User can use this project to start their application by adding more SysConfig modules.

This application does driver and board init and just prints the pass string on the console.
In case of the main core, the print is redirected to the UART console.
For all other cores, CCS prints are used.

# Supported Combinations {#EXAMPLES_EMPTY_COMBOS}

\cond SOC_AM64X
\attention A53 NORTOS support is experimental and is NOT supported by TI. \n
\endcond

\cond SOC_AM64X

 Parameter      | Value
 ---------------|-----------
 CPU + OS       | r5fss0-0 nortos
 ^              | r5fss0-1 nortos
 ^              | r5fss1-0 nortos
 ^              | r5fss1-1 nortos
 ^              | m4fss0-0 nortos
 ^              | a53ss0-0 nortos
 ^              | r5fss0-0 freertos
 ^              | r5fss0-1 freertos
 ^              | r5fss1-0 freertos
 ^              | r5fss1-1 freertos
 ^              | m4fss0-0 freertos
 ^              | a53ss0-0 freertos
 ^              | a53ss0-1 freertos
 Toolchain      | ti-arm-clang
 ^              | arm.gnu.aarch64-none
 Board          | @VAR_BOARD_NAME_LOWER, @VAR_SK_BOARD_NAME_LOWER
 Example folder | examples/empty/

\endcond

\cond SOC_AM243X

 Parameter      | Value
 ---------------|-----------
 CPU + OS       | r5fss0-0 nortos
 ^              | r5fss0-1 nortos
 ^              | r5fss1-0 nortos
 ^              | r5fss1-1 nortos
 ^              | m4fss0-0 nortos
 ^              | r5fss0-0 freertos
 ^              | r5fss0-1 freertos
 ^              | r5fss1-0 freertos
 ^              | r5fss1-1 freertos
 ^              | m4fss0-0 freertos
 Toolchain      | ti-arm-clang
 Boards         | @VAR_BOARD_NAME_LOWER, @VAR_LP_BOARD_NAME_LOWER
 Example folder | examples/empty/

\endcond

\cond SOC_AM263X || SOC_AM263PX

 Parameter      | Value
 ---------------|-----------
 CPU + OS       | r5fss0-0 nortos
 ^              | r5fss0-1 nortos
 ^              | r5fss0-0 freertos
 ^              | r5fss0-1 freertos
 Toolchain      | ti-arm-clang
 Boards         | @VAR_BOARD_NAME_LOWER, @VAR_LP_BOARD_NAME_LOWER
 Example folder | examples/empty/


\cond SOC_AM62X

 Parameter      | Value
 ---------------|-----------
 CPU + OS       | m4fss0-0 nortos
 ^              | m4fss0-0 freertos
 Toolchain      | ti-arm-clang
 Board          | @VAR_BOARD_NAME_LOWER
 Example folder | examples/empty/

\endcond
\endcond
\cond SOC_AM65X

 Parameter      | Value
 ---------------|-----------
 CPU + OS       | r5fss0-0 freertos
 ^              | r5fss0-1 freertos
 Toolchain      | ti-arm-clang
 Board          | @VAR_BOARD_NAME_LOWER
 Example folder | examples/empty/

\endcond
# Steps to Run the Example
\cond SOC_AM263PX || SOC_AM261X
\attention To run or debug multicore RTOS projects, flash SBL_NULL, use OSPI boot mode, and ensure the target configuration has no initialization script
\endcond

\cond SOC_AM263X
\attention To run or debug multicore RTOS projects, flash SBL_NULL, use QSPI boot mode, and ensure the target configuration has no initialization script
\endcond

- **When using CCS projects to build**, import the CCS project for the required combination
  and build it using the CCS project menu (see \ref CCS_PROJECTS_PAGE).
- **When using makefiles to build**, note the required combination and build using
  make command (see \ref MAKEFILE_BUILD_PAGE)
- Launch a CCS debug session and run the executable, see \ref CCS_LAUNCH_PAGE

# Sample Output

Shown below is a sample output when the application is run,

\code
All tests have passed!!
\endcode
\cond SOC_AM64X
**a53 core0:** on UART0(/dev/ttyUSB0)
\code
All tests have passed on a53_core0!!
\endcode
**a53 core1:** on UART1(/dev/ttyUSB2)
\code
All tests have passed on a53_core1!!
\endcode
\endcond
