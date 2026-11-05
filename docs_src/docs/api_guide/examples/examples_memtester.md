# DDR MEMTESTER {#EXAMPLES_MEMTESTER}

[TOC]

\note This example demostrates performing the Memory Testing in R5.

# Introduction

This example performs read and write tests on the DDR memory space with multiple patterns. If either write is not possible, or there is a mismatch of value after reading from the memory space, the test fails. Ensure DDR Init is performed such that the DDR memory space is initialized and can be accessed in the Application.

# Supported Combinations {#EXAMPLES_MEMTESTER_COMBOS}

\cond SOC_AM243X

## AM243X-EVM
 Parameter      | Value
 ---------------|-----------
 CPU + OS       | r5fss0-0 nortos
 Toolchain      | ti-arm-clang
 Board          | @VAR_BOARD_NAME_LOWER
 Example folder | examples/memtester/

\endcond

\cond SOC_AM64X

## AM64X
 Parameter      | Value
 ---------------|-----------
 CPU + OS       | r5fss0-0 nortos
 Toolchain      | ti-arm-clang
 Board          | @VAR_BOARD_NAME_LOWER @VAR_SK_BOARD_NAME_LOWER
 Example folder | examples/memtester/

\endcond

# Steps to Run the Example

- **When using CCS projects to build**, import the CCS project for the required combination
  and build it using the CCS project menu (see \ref CCS_PROJECTS_PAGE).
- **When using makefiles to build**, note the required combination and build using
  make command (see \ref MAKEFILE_BUILD_PAGE)
- Launch a CCS debug session and run the executable, see \ref CCS_LAUNCH_PAGE

# See Also

\ref DRIVERS_DDR_PAGE

# Sample Output

Shown below is a sample output when the application is run,

\code 
Start Memory Test...
Testing Stuck Memory Address
Stuck Memory Address test passed
Testing Random Value
Random Value test passed
Testing Bitwise XOR Comparison
Bitwise XOR test passed
Testing Subtraction Comparison
Subtraction Comparison test passed
Testing Multiplication Comparison
Multiplication Comparison test passed
Testing Divison Comparison
Division Comparison test passed
Testing Bitwise OR Comparison
Bitwise OR Comparison test passed
Testing Bitwise AND Comparison
Bitwise AND Comparison test passed
Testing Sequence Increment Comparison
Sequence Increment Comparison test passed
Testing Solidbits Comparison
Solidbits Comparison passed
Testing Checkerboard Comparison
Checkerboard Comparison test passed
Testing Block Sequence Comparison
Block Sequence Comparison test passed
Testing Walkbit0 Comparison
Walkbit0 Comparison test passed
Testing Walkbit1 Comparison
Walkbit1 Comparison test passed
Testing Bitspread Comparison
Bitspread Comparison test passed
Testing Bitflip Comparison
Bitflip Comparison test passed
Testing 8 bit wide random Comparison
8 bit wide random Comparison test passed
Testing 16 bit wide random Comparison
16 bit wide random Comparison test passed
All test have passed.
\endcode
