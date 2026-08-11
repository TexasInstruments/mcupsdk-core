# ThreadX Task Switch Example {#EXAMPLES_KERNEL_THREADX_TASK_SWITCH}

[TOC]

# Introduction

This example shows usage of direct ThreadX APIs, i.e not via the DPL APIs.
It shows usage of thread APIs, semaphore APIs, and delay APIs.
It also shows how to signal to a ThreadX thread from ISRs.

The example does the below
- Creates two semaphores
- Creates two threads, ping and pong
- Ping and pong threads signal each other using semaphores
- A HW ISR is also created and ping thread is signaled from the ISR
- Thread delay API usage is shown

\note In ThreadX, task priority is inverted compared to FreeRTOS: 0 is the highest priority
and TX_MAX_PRIORITIES-1 is the lowest priority.

# Supported Combinations

\cond SOC_AM261X

 Parameter      | Value
 ---------------|-----------
 CPU + OS       | r5fss0-0 threadx
 Toolchain      | ti-arm-clang
 Boards         | @VAR_BOARD_NAME_LOWER, @VAR_LP_BOARD_NAME_LOWER
 Example folder | examples/kernel/threadx/task_switch

\endcond

\cond SOC_AM263X

 Parameter      | Value
 ---------------|-----------
 CPU + OS       | r5fss0-0 threadx
 Toolchain      | ti-arm-clang
 Boards         | @VAR_BOARD_NAME_LOWER, @VAR_LP_BOARD_NAME_LOWER
 Example folder | examples/kernel/threadx/task_switch

\endcond

\cond SOC_AM263PX

 Parameter      | Value
 ---------------|-----------
 CPU + OS       | r5fss0-0 threadx
 Toolchain      | ti-arm-clang
 Boards         | @VAR_BOARD_NAME_LOWER, @VAR_LP_BOARD_NAME_LOWER
 Example folder | examples/kernel/threadx/task_switch

\endcond

# Steps to Run the Example

- **When using CCS projects to build**, import the CCS project for the required combination
  and build it using the CCS project menu (see \ref CCS_PROJECTS_PAGE).
- **When using makefiles to build**, note the required combination and build using
  make command (see \ref MAKEFILE_BUILD_PAGE)
- Launch a CCS debug session and run the executable, see \ref CCS_LAUNCH_PAGE

# See Also

\ref KERNEL_FREERTOS_PAGE

# Sample Output

Shown below is a sample output when the application is run,

\code
[THREADX TASK SWITCH] ping task ... start !!!

execution time for task switches = 1526081 us
number of task switches = 2000000
time per task switch (semaphore give/take) = 763 ns

execution time for task - ISR - task - task switches = 2140666 us
number of ISRs = 2000000
time per task - ISR - task switch (semaphore give/take) = 1070 ns

[THREADX TASK SWITCH] ping task ... done !!!

All tests have passed!!
\endcode
