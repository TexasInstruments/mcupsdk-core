/*
 *  Copyright (C) 2025 Texas Instruments Incorporated
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *    Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 *    Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the
 *    distribution.
 *
 *    Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 *  A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 *  OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 *  SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 *  LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 *  DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 *  THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 *  (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 *  OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/* ========================================================================== */
/*                             Include Files                                  */
/* ========================================================================== */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <inttypes.h>
#include <unity.h>
#include <kernel/dpl/DebugP.h>
#include <kernel/dpl/ClockP.h>
#include <drivers/soc.h>
#include "ti_drivers_open_close.h"
#include "ti_board_open_close.h"

/* gRamConfig[] is defined in the generated ti_board_open_close.c */
extern Ram_Config gRamConfig[];

/* ========================================================================== */
/*                           Macros & Typedefs                                */
/* ========================================================================== */

#define TEST_RAM_TX_BUF_SIZE      (4096U)
#define TEST_RAM_RX_BUF_SIZE      (4096U)
#define TEST_RAM_MAX_SIZE         (16*1024*1024U)
#define NUM_OF_ITERATIONS         (8U)

#define TEST_PSRAM_PERF_TESTCASES_COUNT  (8U)

typedef struct {
    uint32_t dataSize;
    uint64_t operation_time;
} Psram_PerfResult;

static Psram_PerfResult gPsramReadResults[TEST_PSRAM_PERF_TESTCASES_COUNT];
static Psram_PerfResult gPsramWriteResults[TEST_PSRAM_PERF_TESTCASES_COUNT];

static const uint32_t gPsramPerfSizes[TEST_PSRAM_PERF_TESTCASES_COUNT] = {
    1024U, 2048U, 4096U, 8192U, 16384U, 32768U, 65536U, 131072U,
};

/* ========================================================================== */
/*                             Global Variables                               */
/* ========================================================================== */

uint8_t gRamTestTxBuf[TEST_RAM_TX_BUF_SIZE];

uint8_t gRamTestRxBuf[TEST_RAM_RX_BUF_SIZE] __attribute__((aligned(128U)));

/* Single buffer for performance tests (128KB, cache-line aligned for DMA) */
#define TEST_PSRAM_PERF_BUF_SIZE  (131072U)  /* 128KB */
static uint8_t gPsramPerfBuf[TEST_PSRAM_PERF_BUF_SIZE] __attribute__((aligned(128U)));

/* ========================================================================== */
/*                 Internal Function Declarations                             */
/* ========================================================================== */

static void test_ram_fill_io_buffers(void);
static void test_ram_readwrite_random(void *args);
static void test_ram_readwrite_fullmem(void *args);
static void test_ram_io_compare(uint32_t offset,uint32_t len,uint32_t startIdx);
static uint32_t getRandomNumber(uint32_t min,uint32_t max);

/* Helpers: modify OSPI attrs before re-opening (must be called with OSPI closed) */
static void psram_set_phy(uint32_t enable);
static void psram_set_dma(uint32_t enable);
/* Core performance runner: write then time reads+writes for all sizes */
static void psram_run_perf_test(const char *modeName);
/* Print benchmark tables */
static void psram_print_perf_results(const char *modeName);

/* Test 14237: PHY + CPU (no DMA) read/write performance */
static void test_psram_phy_cpu(void *args);
/* Test 14238: PHY + DMA read/write performance */
static void test_psram_phy_dma(void *args);
/* Test 14239: No PHY + CPU (no DMA) read/write performance */
static void test_psram_nophy_cpu(void *args);
/* Test 14240: No PHY + DMA read/write performance */
static void test_psram_nophy_dma(void *args);

void test_main(void *args)
{
    UNITY_BEGIN();
    srand(time(0));
    Drivers_open();
    RUN_TEST(test_ram_readwrite_random, 14235, NULL);
    Drivers_close();

    Drivers_open();
    RUN_TEST(test_ram_readwrite_fullmem, 14236, NULL);
    Drivers_close();

    Drivers_open();
    RUN_TEST(test_psram_nophy_cpu, 15767, NULL);
    Drivers_close();
    
    Drivers_open();
    RUN_TEST(test_psram_nophy_dma, 15768, NULL);
    Drivers_close();

    Drivers_open();
    RUN_TEST(test_psram_phy_cpu, 15769, NULL);
    Drivers_close();

    Drivers_open();
    RUN_TEST(test_psram_phy_dma, 15770, NULL);
    Drivers_close();

    UNITY_END();
    return;
}

/* Unity framework required information */
void setUp(void)
{
}

void tearDown(void)
{
}

static uint32_t getRandomNumber(uint32_t min,uint32_t max)
{
    uint32_t range = max - min + 1;
    return rand()%range + min;
}

static void test_ram_fill_io_buffers(void)
{
    
    for(uint32_t i=0;i<TEST_RAM_TX_BUF_SIZE;i++)
    {
        gRamTestTxBuf[i] = getRandomNumber(i,TEST_RAM_TX_BUF_SIZE)%256;
        gRamTestRxBuf[i] = 0;
    }
}

static void test_ram_io_compare(uint32_t offset,uint32_t len,uint32_t startIdx)
{
    int32_t retVal = SystemP_SUCCESS;

    retVal = Ram_write(gRamHandle[CONFIG_RAM0], offset, gRamTestTxBuf + startIdx, len);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    retVal = Ram_read(gRamHandle[CONFIG_RAM0], offset, gRamTestRxBuf + startIdx, len);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    retVal = memcmp(gRamTestRxBuf+startIdx,gRamTestTxBuf+startIdx,len);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

}

static void test_ram_readwrite_random(void *args)
{
    int32_t retVal = SystemP_SUCCESS;
    uint32_t offset,len,startIdx;

    for(uint32_t i=0;i<NUM_OF_ITERATIONS;i++)
    {
        retVal = Board_driversOpen();
        TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

        offset = getRandomNumber(0,TEST_RAM_MAX_SIZE);    
        if(offset%4 != 0) 
        {
            offset -= offset % 4;
        }

        len = getRandomNumber(2,TEST_RAM_TX_BUF_SIZE);
        if(len%4 != 0)
        {
            len -= len % 4;
        }

        if(TEST_RAM_MAX_SIZE-offset <= len)
        {
            len = TEST_RAM_MAX_SIZE-offset;
        }

        startIdx = getRandomNumber(0,TEST_RAM_TX_BUF_SIZE-len);
        if(startIdx%4 != 0) 
        {
            startIdx -= startIdx % 4;
        }

        test_ram_fill_io_buffers();
        test_ram_io_compare(offset,len,startIdx);

        Board_driversClose();

    }
}

static void test_ram_readwrite_fullmem(void *args)
{
    int32_t retVal = SystemP_SUCCESS;
    uint32_t offset = 0;
    uint32_t i;

    retVal = Board_driversOpen();
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    test_ram_fill_io_buffers();

    for(i=0;i<(TEST_RAM_MAX_SIZE/TEST_RAM_TX_BUF_SIZE);i++)
    {
        retVal = Ram_write(gRamHandle[CONFIG_RAM0], offset + i*TEST_RAM_TX_BUF_SIZE, gRamTestTxBuf, TEST_RAM_TX_BUF_SIZE);
        TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);
    }

    for(i=0;i<(TEST_RAM_MAX_SIZE/TEST_RAM_RX_BUF_SIZE);i++)
    {
        retVal = Ram_read(gRamHandle[CONFIG_RAM0], offset + i*TEST_RAM_RX_BUF_SIZE, gRamTestRxBuf, TEST_RAM_RX_BUF_SIZE);
        TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

        retVal = memcmp(gRamTestRxBuf,gRamTestTxBuf,TEST_RAM_RX_BUF_SIZE);
        TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

        memset(gRamTestRxBuf, '\0', TEST_RAM_RX_BUF_SIZE);
    }

    Board_driversClose();

}

/* ========================================================================== */
/*          PSRAM PHY/DMA Performance Test Helpers and Test Cases             */
/* ========================================================================== */

static void psram_set_phy(uint32_t enable)
{
    /* gOspiConfig[].attrs points into the non-const gOspiAttrs[] in
     * ti_drivers_config.c - cast away const to update before re-open */
    ((OSPI_Attrs *)(gOspiConfig[CONFIG_OSPI0].attrs))->phyEnable = enable;
}

static void psram_set_dma(uint32_t enable)
{
    ((OSPI_Attrs *)(gOspiConfig[CONFIG_OSPI0].attrs))->dmaEnable = enable;
}

static void psram_print_perf_results(const char *modeName)
{
    double cpuClkMHz = SOC_getSelfCpuClk() / 1000000;

    DebugP_log("BENCHMARK START - PSRAM - READ/WRITE PERFORMANCE [%s]\r\n", modeName);
    DebugP_log("- CPU operating speed  : R5F with %dMHz\r\n", (uint32_t)cpuClkMHz);
    DebugP_log("| Size(B)   | Wr Time(us) | Wr Tput(Mbps) | Rd Time(us) | Rd Tput(Mbps) |\r\n");
    DebugP_log("|-----------|-------------|---------------|-------------|---------------|\r\n");
    for(uint32_t i = 0U; i < TEST_PSRAM_PERF_TESTCASES_COUNT; i++)
    {
        double wrTput = 0.0, rdTput = 0.0;
        if(gPsramWriteResults[i].operation_time > 0U)
        {
            wrTput = ((double)gPsramWriteResults[i].dataSize * 8.0) /
                     (double)gPsramWriteResults[i].operation_time;
        }
        if(gPsramReadResults[i].operation_time > 0U)
        {
            rdTput = ((double)gPsramReadResults[i].dataSize * 8.0) /
                     (double)gPsramReadResults[i].operation_time;
        }
        DebugP_log("| %9u | %11" PRIu64 " | %13f | %11" PRIu64 " | %13f |\r\n",
                   gPsramPerfSizes[i],
                   gPsramWriteResults[i].operation_time,
                   wrTput,
                   gPsramReadResults[i].operation_time,
                   rdTput);
    }
    DebugP_log("BENCHMARK END\r\n");
}

static void psram_run_perf_test(const char *modeName)
{
    int32_t retVal = SystemP_SUCCESS;
    uint64_t startTime, endTime;
    uint32_t i;

    /* Write then read for each size, timing both */
    for(i = 0U; i < TEST_PSRAM_PERF_TESTCASES_COUNT; i++)
    {
        uint32_t sz = gPsramPerfSizes[i];

        /* Fill buffer with a known pattern */
        for(uint32_t j = 0U; j < sz; j++)
        {
            gPsramPerfBuf[j] = (uint8_t)(j % 256U);
        }

        /* Write */
        startTime = ClockP_getTimeUsec();
        retVal = Ram_write(gRamHandle[CONFIG_RAM0], 0U, gPsramPerfBuf, sz);
        endTime = ClockP_getTimeUsec();
        TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);
        gPsramWriteResults[i].dataSize = sz;
        gPsramWriteResults[i].operation_time = endTime - startTime;

        /* Clear buffer before read */
        memset(gPsramPerfBuf, 0, sz);

        /* Read */
        startTime = ClockP_getTimeUsec();
        retVal = Ram_read(gRamHandle[CONFIG_RAM0], 0U, gPsramPerfBuf, sz);
        endTime = ClockP_getTimeUsec();
        TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);
        gPsramReadResults[i].dataSize = sz;
        gPsramReadResults[i].operation_time = endTime - startTime;

        /* Verify correctness: check if read data matches expected pattern */
        for(uint32_t j = 0U; j < sz; j++)
        {
            uint8_t expected = (uint8_t)(j % 256U);
            if(gPsramPerfBuf[j] != expected)
            {
                TEST_FAIL_MESSAGE("PSRAM read data verification failed");
                break;
            }
        }
    }

    psram_print_perf_results(modeName);
}

static void test_psram_phy_cpu(void *args)
{
    int32_t retVal;

    /* PHY=on, DMA=off — close OSPI, update attrs, reopen */
    Drivers_ospiClose();
    psram_set_phy(TRUE);
    psram_set_dma(FALSE);
    Drivers_ospiOpen();

    retVal = Board_driversOpen();
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    DebugP_log("[PSRAM PHY CPU] phyEnable=1 dmaEnable=0\r\n");
    DebugP_log("[PSRAM PHY CPU] PHY tuning success = %u\r\n",
               OSPI_getPhyEnableSuccess(gOspiHandle[CONFIG_OSPI0]));

    psram_run_perf_test("PHY-CPU");

    Board_driversClose();
}

static void test_psram_phy_dma(void *args)
{
    int32_t retVal;

    /* PHY=on, DMA=on */
    Drivers_ospiClose();
    psram_set_phy(TRUE);
    psram_set_dma(TRUE);
    Drivers_ospiOpen();

    retVal = Board_driversOpen();
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    DebugP_log("[PSRAM PHY DMA] phyEnable=1 dmaEnable=1\r\n");
    DebugP_log("[PSRAM PHY DMA] PHY tuning success = %u\r\n",
               OSPI_getPhyEnableSuccess(gOspiHandle[CONFIG_OSPI0]));

    psram_run_perf_test("PHY-DMA");

    Board_driversClose();
}

static void test_psram_nophy_cpu(void *args)
{
    int32_t retVal;

    /* PHY=off, DMA=off */
    Drivers_ospiClose();
    psram_set_phy(FALSE);
    psram_set_dma(FALSE);
    Drivers_ospiOpen();

    retVal = Board_driversOpen();
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    DebugP_log("[PSRAM No-PHY CPU] phyEnable=0 dmaEnable=0\r\n");

    psram_run_perf_test("NoPHY-CPU");

    Board_driversClose();
}

static void test_psram_nophy_dma(void *args)
{
    int32_t retVal;

    /* PHY=off, DMA=on */
    Drivers_ospiClose();
    psram_set_phy(FALSE);
    psram_set_dma(TRUE);
    Drivers_ospiOpen();

    retVal = Board_driversOpen();
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    DebugP_log("[PSRAM No-PHY DMA] phyEnable=0 dmaEnable=1\r\n");

    psram_run_perf_test("NoPHY-DMA");

    Board_driversClose();
}