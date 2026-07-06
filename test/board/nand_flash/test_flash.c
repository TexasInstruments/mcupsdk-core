/*
 *  Copyright (C) 2021 Texas Instruments Incorporated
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
#include <string.h>
#include <inttypes.h>
#include <unity.h>
#include <kernel/dpl/DebugP.h>
#include <drivers/pmu.h>
#include "drivers/pmu/pmu.c"
#include "ti_drivers_open_close.h"
#include "ti_board_open_close.h"
#include <kernel/dpl/CycleCounterP.h>
#include <drivers/soc.h>

/* ========================================================================== */
/*                           Macros & Typedefs                                */
/* ========================================================================== */

#if defined (SOC_AM273X) || defined (SOC_AWR294X) || defined (SOC_AM263X) || defined (SOC_AM263PX) || defined (SOC_AM261X)
#define TEST_FLASH_OFFSET_BASE      (0x10000U)
#else
#define TEST_FLASH_OFFSET_BASE      (0x200000U)
#endif
#define TEST_FLASH_DATA_SIZE        (1024U)
#define TEST_FLASH_TX_BUF_SIZE      (2048U)
#define TEST_FLASH_RX_BUF_SIZE      (2048U)
#define TEST_FLASH_BUF_SIZE_BLOCK   (128*1024U)
#define TEST_FLASH_BUF_LEN_ODD      (15U)
#define TEST_FLASH_BYTE_OFFSET_ODD  (7U)
#define TEST_FLASH_TEMP_BUF_SIZE    (32U)
#define TEST_FLASH_BUF_LEN_ODD_DMA  (2021U)
#define NUM_OF_ITERATIONS           (1U)
#define CHIP_SEL_PIN (37)

#if defined(SOC_AM263PX) || defined(SOC_AM261X)
#define TEST_NAND_PERF_TESTCASES_COUNT  (8U)
#define TEST_NAND_PERF_BLK_START        (4U)
#define TEST_NAND_PHY_BLK_ON            (2U)
#define TEST_NAND_PHY_BLK_OFF           (3U)
#define TEST_NAND_INDAC_BLK             (12U)
#endif

/* ========================================================================== */
/*                             Global Variables                               */
/* ========================================================================== */

uint8_t gFlashTestTxBuf[TEST_FLASH_TX_BUF_SIZE];

uint8_t gFlashTestRxBuf[TEST_FLASH_RX_BUF_SIZE] __attribute__((aligned(128U)));

uint8_t gFlashTestBuf[TEST_FLASH_BUF_SIZE_BLOCK] __attribute__((aligned(128U)));

#if defined(SOC_AM263PX) || defined(SOC_AM261X)
typedef struct {
    uint32_t dataSize;
    uint64_t operation_time;
} NandFlash_PerfResult;

NandFlash_PerfResult gNandPerfResults[TEST_NAND_PERF_TESTCASES_COUNT];

static const uint32_t gNandPerfSizes[TEST_NAND_PERF_TESTCASES_COUNT] = {
    1024U, 2048U, 4096U, 8192U, 16384U, 32768U, 65536U, 131072U
};
#endif

/* ========================================================================== */
/*                 Internal Function Declarations                             */
/* ========================================================================== */

/* Testcases */


/**
 * @brief wirte one complete page of 2KB in block 0 and then read it back and then compare
 *
 * @param args
 */
static void test_flash_readwrite_fullpage(void *args);
/**
 * @brief wirte 2Kb of data across 2 pages without any discontinuity of block 16
 *
 * @param args
 */
static void test_flash_readwrite_halfpage(void *args);

static void test_flash_readwrite_block(void *args);

static void test_flash_readwrite_1MB(void *args);

#if defined(SOC_AM263PX) || defined(SOC_AM261X)
/* Helper: set DMA enable/disable on the OSPI LLD init object */
static void nand_set_dma(uint32_t enable);
/* Helper: print performance benchmark results */
static void nand_print_perf_results(const char *modeName);
/* Helper: write data for all perf sizes then time reads */
static void nand_run_perf_test(uint32_t blkStart, const char *modeName);

/* Test 12260: PHY on vs PHY off data integrity comparison */
static void test_nand_flash_phy_mode(void *args);
/* Test 12261: DAC mode, CPU (no DMA) read performance */
static void test_nand_flash_dac_cpu(void *args);
/* Test 12262: DAC mode, DMA read performance */
static void test_nand_flash_dac_dma(void *args);
/* Test 12263: INDAC mode, CPU (no DMA) read performance */
static void test_nand_flash_indac_cpu(void *args);
/* Test 12264: INDAC mode, DMA read performance */
static void test_nand_flash_indac_dma(void *args);
/* Test 12265: INDAC mode full-page correctness test */
static void test_nand_flash_indac_fullpage(void *args);
#endif

/* ========================================================================== */
/*                          Function Definitions                              */
/* ========================================================================== */

PMU_ProfileObject gProfileObject;

PMU_EventCfg gPmuEventCfg[3] =
{
    {
        .name = "ICache Miss",
        .type = CSL_ARM_R5_PMU_EVENT_TYPE_ICACHE_MISS,
    },
    {
        .name = "DCache Access",
        .type = CSL_ARM_R5_PMU_EVENT_TYPE_DCACHE_ACCESS,
    },
    {
        .name = "DCache Miss",
        .type = CSL_ARM_R5_PMU_EVENT_TYPE_DCACHE_MISS,
    },
};

PMU_Config gPmuConfig =
{
    .bCycleCounter = TRUE,
    .numEventCounters = 3U,
    .eventCounters = gPmuEventCfg,
};


void nand_flash_chip_select(uint32_t gpioAddress,uint32_t pinNum)
{
    GPIO_setDirMode(gpioAddress, pinNum, 0);

    GPIO_pinWriteLow(gpioAddress, pinNum);
}

void getSpeed(uint32_t index,uint32_t dataSize)
{
    uint64_t clk_frequency = SOC_getSelfCpuClk();
    PMU_ProfilePoint *p = &gProfileObject.point[index];
    uint32_t cycleCount = p->cycleCount.value;
    uint64_t speed = ((float)clk_frequency/cycleCount)*dataSize;

    DebugP_log("Speed in Bps %lld \r \n",speed);
}

void test_main(void *args)
{
    UNITY_BEGIN();

    uint32_t    gpioBaseAddr, pinNum;
    gpioBaseAddr = (uint32_t) AddrTranslateP_getLocalAddr(CSL_GPIO0_U_BASE);
    pinNum       = CHIP_SEL_PIN;

    /* Open OSPI and other drivers */

    //test1
    Drivers_open();
    PMU_init(&gPmuConfig);

    nand_flash_chip_select(gpioBaseAddr,pinNum);

    RUN_TEST(test_flash_readwrite_fullpage, 12256, NULL);

    /* Close OSPI and other drivers */
    Drivers_close();

    //test2
    Drivers_open();
    PMU_init(&gPmuConfig);

    nand_flash_chip_select(gpioBaseAddr,pinNum);

    RUN_TEST(test_flash_readwrite_halfpage, 12257, NULL);

    /* Close OSPI and other drivers */
    Drivers_close();

    //test3
    Drivers_open();
    PMU_init(&gPmuConfig);

    nand_flash_chip_select(gpioBaseAddr,pinNum);

    RUN_TEST(test_flash_readwrite_block, 12258, NULL);

    /* Close OSPI and other drivers */
    Drivers_close();

    //test4
    Drivers_open();
    PMU_init(&gPmuConfig);

    nand_flash_chip_select(gpioBaseAddr,pinNum);

    RUN_TEST(test_flash_readwrite_1MB, 12259, NULL);

    /* Close OSPI and other drivers */
    Drivers_close();

#if defined(SOC_AM263PX) || defined(SOC_AM261X)
    //test5: PHY on vs PHY off
    Drivers_open();
    PMU_init(&gPmuConfig);

    nand_flash_chip_select(gpioBaseAddr,pinNum);

    RUN_TEST(test_nand_flash_phy_mode, 15761, NULL);

    Drivers_close();

    //test6: DAC mode, CPU (no DMA) read performance
    Drivers_open();
    PMU_init(&gPmuConfig);

    nand_flash_chip_select(gpioBaseAddr,pinNum);

    RUN_TEST(test_nand_flash_dac_cpu, 15762, NULL);

    Drivers_close();

    //test7: DAC mode, DMA read performance
    Drivers_open();
    PMU_init(&gPmuConfig);

    nand_flash_chip_select(gpioBaseAddr,pinNum);

    RUN_TEST(test_nand_flash_dac_dma, 15763, NULL);

    Drivers_close();

    //test8: INDAC mode, CPU (no DMA) read performance
    Drivers_open();
    PMU_init(&gPmuConfig);

    nand_flash_chip_select(gpioBaseAddr,pinNum);

    RUN_TEST(test_nand_flash_indac_cpu, 15765, NULL);

    Drivers_close();

    //test9: INDAC mode, DMA read performance
    Drivers_open();
    PMU_init(&gPmuConfig);

    nand_flash_chip_select(gpioBaseAddr,pinNum);

    RUN_TEST(test_nand_flash_indac_dma, 15764, NULL);

    Drivers_close();

    //test10: INDAC mode full-page correctness
    Drivers_open();
    PMU_init(&gPmuConfig);

    nand_flash_chip_select(gpioBaseAddr,pinNum);

    RUN_TEST(test_nand_flash_indac_fullpage, 15766, NULL);

    Drivers_close();
#endif /* SOC_AM263PX || SOC_AM261X */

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

/* Testcases*/
static void test_flash_readwrite_fullpage(void *args)
{
    // flash open
    // flash close
    // flash erase
    // flash reset
    // flash read
    // flash write

    int32_t retVal = SystemP_SUCCESS;
    uint32_t blk, offset, page;

    /* Open Flash drivers with OSPI instance as input */
    retVal = Board_driversOpen();
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    // flash reset
    retVal += Flash_reset(gFlashHandle[CONFIG_FLASH0]);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    offset = TEST_FLASH_OFFSET_BASE;

    retVal += Flash_offsetToBlkPage(gFlashHandle[CONFIG_FLASH0], offset, &blk, &page);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    // block erase
    retVal += Flash_eraseBlk(gFlashHandle[CONFIG_FLASH0], blk);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    // buffer init

    for(uint32_t i=0;i<TEST_FLASH_TX_BUF_SIZE;i++)
    {
       gFlashTestTxBuf[i] = (i%256);
       gFlashTestRxBuf[i] = 0;
    }

    //flash write

    retVal = Flash_write(gFlashHandle[CONFIG_FLASH0], offset, gFlashTestTxBuf, TEST_FLASH_TX_BUF_SIZE);

    if(SystemP_SUCCESS != retVal)
    {
        DebugP_log("[Flash Test] Flash_write failed for offset 0x%X !!!\r\n", offset);
    }

    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    // flash read back
    retVal += Flash_read(gFlashHandle[CONFIG_FLASH0], offset, gFlashTestRxBuf, TEST_FLASH_RX_BUF_SIZE);

    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    // compare
    for(uint32_t i=0;i<TEST_FLASH_RX_BUF_SIZE;i++)
    {
        if(gFlashTestRxBuf[i] != gFlashTestTxBuf[i])
        {
            retVal = SystemP_FAILURE;
            break;
        }
    }

    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);
    Board_driversClose();
}

static void test_flash_readwrite_halfpage(void *args)
{
    int32_t retVal = SystemP_SUCCESS;
    uint32_t blk, offset1, offset2, page;

    retVal = Board_driversOpen();
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);


    // flash reset
    retVal += Flash_reset(gFlashHandle[CONFIG_FLASH0]);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    blk=16;
    page=1;

    retVal += Flash_blkPageToOffset(gFlashHandle[CONFIG_FLASH0],&offset1,blk,page);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    page=2;

    retVal += Flash_blkPageToOffset(gFlashHandle[CONFIG_FLASH0],&offset2,blk,page);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    offset2 = offset2 + TEST_FLASH_TX_BUF_SIZE;

     // block erase
    retVal += Flash_eraseBlk(gFlashHandle[CONFIG_FLASH0], blk);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    uint32_t i;

    for(i=0;i<TEST_FLASH_TX_BUF_SIZE;i++)
    {
        gFlashTestTxBuf[i] = (i%256);
        gFlashTestRxBuf[i] = 0;
    }

    //flash write

    retVal = Flash_write(gFlashHandle[CONFIG_FLASH0], offset1, gFlashTestTxBuf, TEST_FLASH_DATA_SIZE);

    if(SystemP_SUCCESS != retVal)
    {
        DebugP_log("[Flash Test] Flash_write failed for offset 0x%X !!!\r\n", offset1);
    }

    retVal = Flash_write(gFlashHandle[CONFIG_FLASH0], offset2, (uint8_t *)( gFlashTestTxBuf + TEST_FLASH_DATA_SIZE ), TEST_FLASH_DATA_SIZE);

    if(SystemP_SUCCESS != retVal)
    {
        DebugP_log("[Flash Test] Flash_write failed for offset 0x%X !!!\r\n", offset2);
    }

    // read back

    retVal = Flash_read(gFlashHandle[CONFIG_FLASH0], offset1, gFlashTestRxBuf, TEST_FLASH_DATA_SIZE);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    retVal = Flash_read(gFlashHandle[CONFIG_FLASH0], offset2,  (uint8_t *)( gFlashTestRxBuf + TEST_FLASH_DATA_SIZE ), TEST_FLASH_DATA_SIZE);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);


    // compare
    for(i=0;i<TEST_FLASH_RX_BUF_SIZE;i++)
    {
        if(gFlashTestRxBuf[i]!=gFlashTestTxBuf[i])
        {
            retVal = SystemP_FAILURE;
            break;
        }
    }

    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);
    Board_driversClose();
}

static void test_flash_readwrite_block(void *args){

    int32_t retVal = SystemP_SUCCESS;
    uint32_t blk, offset, page;

    /* Open Flash drivers with OSPI instance as input */
    retVal = Board_driversOpen();
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    // flash reset
    retVal += Flash_reset(gFlashHandle[CONFIG_FLASH0]);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    offset = 0;

    retVal += Flash_offsetToBlkPage(gFlashHandle[CONFIG_FLASH0], offset, &blk, &page);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    // block erase
    retVal += Flash_eraseBlk(gFlashHandle[CONFIG_FLASH0], blk);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    for(uint32_t i=0;i<TEST_FLASH_BUF_SIZE_BLOCK;i++)
    {
       gFlashTestBuf[i] = (i%256);
    }

    //flash write
    retVal += Flash_write(gFlashHandle[CONFIG_FLASH0], offset, gFlashTestBuf, TEST_FLASH_BUF_SIZE_BLOCK);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    for(uint32_t i=0;i<TEST_FLASH_BUF_SIZE_BLOCK;i++)
    {
       gFlashTestBuf[i] = 0;
    }

    //flash read back
    retVal += Flash_read(gFlashHandle[CONFIG_FLASH0], offset, gFlashTestBuf, TEST_FLASH_BUF_SIZE_BLOCK);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    // compare
    for(uint32_t i=0;i<TEST_FLASH_BUF_SIZE_BLOCK;i++)
    {
        if(gFlashTestBuf[i]!=(i%256))
        {
            retVal = SystemP_FAILURE;
            break;
        }
    }

    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);
    Board_driversClose();
}

static void test_flash_readwrite_1MB(void *args)
{
    int32_t retVal = SystemP_SUCCESS;
    uint32_t blk, offset, page;

    /* Open Flash drivers with OSPI instance as input */
    retVal = Board_driversOpen();
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    // flash reset
    retVal += Flash_reset(gFlashHandle[CONFIG_FLASH0]);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    offset = 0;

    for(uint32_t i=0;i<TEST_FLASH_BUF_SIZE_BLOCK;i++)
    {
       gFlashTestBuf[i] = (i%256);
    }

    for(uint32_t i=0;i<8;i++)
    {
        offset += i*TEST_FLASH_BUF_SIZE_BLOCK;
        retVal += Flash_offsetToBlkPage(gFlashHandle[CONFIG_FLASH0], offset, &blk, &page);
        TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

        // block erase
        retVal += Flash_eraseBlk(gFlashHandle[CONFIG_FLASH0], blk);
        TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

        //flash write
        retVal += Flash_write(gFlashHandle[CONFIG_FLASH0], offset, gFlashTestBuf, TEST_FLASH_BUF_SIZE_BLOCK);
        TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);
    }

    offset = 0;

    for(uint32_t i=0;i<TEST_FLASH_BUF_SIZE_BLOCK;i++)
    {
       gFlashTestBuf[i] = 0;
    }

    for(uint32_t i=0;i<8;i++)
    {
        offset += i*TEST_FLASH_BUF_SIZE_BLOCK;

        //flash read back
        retVal += Flash_read(gFlashHandle[CONFIG_FLASH0], offset, gFlashTestBuf, TEST_FLASH_BUF_SIZE_BLOCK);
        TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

        // compare
        for(uint32_t i=0;i<TEST_FLASH_BUF_SIZE_BLOCK;i++)
        {
            if(gFlashTestBuf[i]!=(i%256))
            {
                retVal = SystemP_FAILURE;
                break;
            }
            gFlashTestBuf[i]=0;
        }

        TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);
    }

    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);
    Board_driversClose();
}

#if defined(SOC_AM263PX) || defined(SOC_AM261X)

static void nand_set_dma(uint32_t enable)
{
    OSPI_Handle ospiHandle = gOspiHandle[CONFIG_OSPI0];
    OSPI_Object *obj = ((OSPI_Config *)ospiHandle)->object;
    OSPILLD_Handle hOspi = &obj->ospilldObject;
    hOspi->hOspiInit->dmaEnable = enable;
}

static void nand_print_perf_results(const char *modeName)
{
    double cpuClkMHz = SOC_getSelfCpuClk() / 1000000;
    double throughput;
    DebugP_log("BENCHMARK START - NAND FLASH - READ PERFORMANCE [%s]\r\n", modeName);
    DebugP_log("- CPU operating speed  : R5F with %dMHz\r\n", (uint32_t)cpuClkMHz);
    DebugP_log("| Size(B)   | Time(us) | Throughput(Mbps) |\r\n");
    DebugP_log("|-----------|----------|------------------|\r\n");
    for(uint32_t i = 0U; i < TEST_NAND_PERF_TESTCASES_COUNT; i++)
    {
        if(gNandPerfResults[i].operation_time > 0U)
        {
            throughput = ((double)gNandPerfResults[i].dataSize * 8.0) /
                         (double)gNandPerfResults[i].operation_time;
            DebugP_log("| %9u | %8" PRIu64 " | %16f |\r\n",
                       gNandPerfResults[i].dataSize,
                       gNandPerfResults[i].operation_time,
                       throughput);
        }
    }
    DebugP_log("BENCHMARK END\r\n");
}

static void nand_run_perf_test(uint32_t blkStart, const char *modeName)
{
    int32_t retVal = SystemP_SUCCESS;
    uint32_t blk, page, offset;
    uint64_t startTime, endTime;
    uint32_t maxSize = gNandPerfSizes[TEST_NAND_PERF_TESTCASES_COUNT - 1U];
    uint32_t blocksNeeded = (maxSize + TEST_FLASH_BUF_SIZE_BLOCK - 1U) / TEST_FLASH_BUF_SIZE_BLOCK;
    uint32_t i;

    /* Fill tx buffer with pattern */
    for(i = 0U; i < TEST_FLASH_BUF_SIZE_BLOCK; i++)
    {
        gFlashTestBuf[i] = (uint8_t)(i % 256U);
    }

    /* Erase and write blocks needed to cover max test size */
    for(i = 0U; i < blocksNeeded; i++)
    {
        Flash_blkPageToOffset(gFlashHandle[CONFIG_FLASH0], &offset, blkStart + i, 0U);
        Flash_offsetToBlkPage(gFlashHandle[CONFIG_FLASH0], offset, &blk, &page);
        retVal = Flash_eraseBlk(gFlashHandle[CONFIG_FLASH0], blk);
        TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);
        retVal = Flash_write(gFlashHandle[CONFIG_FLASH0], offset, gFlashTestBuf, TEST_FLASH_BUF_SIZE_BLOCK);
        TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);
    }

    /* Time reads for each data size */
    Flash_blkPageToOffset(gFlashHandle[CONFIG_FLASH0], &offset, blkStart, 0U);
    for(i = 0U; i < TEST_NAND_PERF_TESTCASES_COUNT; i++)
    {
        uint32_t readSize = gNandPerfSizes[i];
        memset(gFlashTestBuf, 0, readSize);
        startTime = ClockP_getTimeUsec();
        retVal = Flash_read(gFlashHandle[CONFIG_FLASH0], offset, gFlashTestBuf, readSize);
        endTime = ClockP_getTimeUsec();
        TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);
        gNandPerfResults[i].dataSize = readSize;
        gNandPerfResults[i].operation_time = endTime - startTime;
    }

    nand_print_perf_results(modeName);

    /* Verify data correctness for smallest read size */
    Flash_blkPageToOffset(gFlashHandle[CONFIG_FLASH0], &offset, blkStart, 0U);
    memset(gFlashTestBuf, 0, gNandPerfSizes[0]);
    retVal = Flash_read(gFlashHandle[CONFIG_FLASH0], offset, gFlashTestBuf, gNandPerfSizes[0]);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);
    for(i = 0U; i < gNandPerfSizes[0]; i++)
    {
        if(gFlashTestBuf[i] != (uint8_t)(i % 256U))
        {
            retVal = SystemP_FAILURE;
            break;
        }
    }
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);
}

static void test_nand_flash_phy_mode(void *args)
{
    int32_t retVal = SystemP_SUCCESS;
    uint32_t blk, offset, page;
    OSPI_Handle ospiHandle = gOspiHandle[CONFIG_OSPI0];

    /* --- Part 1: PHY enabled (tuned during Board_driversOpen) --- */
    retVal = Board_driversOpen();
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    uint32_t phySuccess = OSPI_getPhyEnableSuccess(ospiHandle);
    DebugP_log("[NAND PHY Test] PHY tuning success = %u\r\n", phySuccess);

    Flash_blkPageToOffset(gFlashHandle[CONFIG_FLASH0], &offset, TEST_NAND_PHY_BLK_ON, 0U);
    Flash_offsetToBlkPage(gFlashHandle[CONFIG_FLASH0], offset, &blk, &page);
    retVal = Flash_eraseBlk(gFlashHandle[CONFIG_FLASH0], blk);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    for(uint32_t i = 0U; i < TEST_FLASH_TX_BUF_SIZE; i++)
    {
        gFlashTestTxBuf[i] = (uint8_t)(i % 256U);
        gFlashTestRxBuf[i] = 0U;
    }

    retVal = Flash_write(gFlashHandle[CONFIG_FLASH0], offset, gFlashTestTxBuf, TEST_FLASH_TX_BUF_SIZE);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    retVal = Flash_read(gFlashHandle[CONFIG_FLASH0], offset, gFlashTestRxBuf, TEST_FLASH_TX_BUF_SIZE);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    for(uint32_t i = 0U; i < TEST_FLASH_TX_BUF_SIZE; i++)
    {
        if(gFlashTestRxBuf[i] != gFlashTestTxBuf[i])
        {
            retVal = SystemP_FAILURE;
            break;
        }
    }
    DebugP_log("[NAND PHY Test] PHY ON: read/write %s\r\n",
               (retVal == SystemP_SUCCESS) ? "PASSED" : "FAILED");
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    Board_driversClose();

    /* --- Part 2: PHY disabled --- */
    OSPI_disablePhy(ospiHandle);

    retVal = Board_driversOpen();
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    // retVal = Flash_reset(gFlashHandle[CONFIG_FLASH0]);
    // TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    DebugP_log("[NAND PHY Test] PHY enabled flag = %u (should be 0)\r\n",
               OSPI_isPhyEnable(ospiHandle));

    Flash_blkPageToOffset(gFlashHandle[CONFIG_FLASH0], &offset, TEST_NAND_PHY_BLK_OFF, 0U);
    Flash_offsetToBlkPage(gFlashHandle[CONFIG_FLASH0], offset, &blk, &page);
    retVal = Flash_eraseBlk(gFlashHandle[CONFIG_FLASH0], blk);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    for(uint32_t i = 0U; i < TEST_FLASH_TX_BUF_SIZE; i++)
    {
        gFlashTestTxBuf[i] = (uint8_t)(i % 256U);
        gFlashTestRxBuf[i] = 0U;
    }

    retVal = Flash_write(gFlashHandle[CONFIG_FLASH0], offset, gFlashTestTxBuf, TEST_FLASH_TX_BUF_SIZE);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    retVal = Flash_read(gFlashHandle[CONFIG_FLASH0], offset, gFlashTestRxBuf, TEST_FLASH_TX_BUF_SIZE);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    for(uint32_t i = 0U; i < TEST_FLASH_TX_BUF_SIZE; i++)
    {
        if(gFlashTestRxBuf[i] != gFlashTestTxBuf[i])
        {
            retVal = SystemP_FAILURE;
            break;
        }
    }
    DebugP_log("[NAND PHY Test] PHY OFF: read/write %s\r\n",
               (retVal == SystemP_SUCCESS) ? "PASSED" : "FAILED");
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    Board_driversClose();
}

static void test_nand_flash_dac_cpu(void *args)
{
    int32_t retVal;
    OSPI_Handle ospiHandle = gOspiHandle[CONFIG_OSPI0];

    retVal = Board_driversOpen();
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    // retVal = Flash_reset(gFlashHandle[CONFIG_FLASH0]);
    // TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    OSPI_enableDacMode(ospiHandle);
    nand_set_dma(FALSE);

    DebugP_log("[NAND DAC CPU] DAC=%u DMA=0\r\n", OSPI_isDacEnable(ospiHandle));

    nand_run_perf_test(TEST_NAND_PERF_BLK_START, "DAC-CPU");

    Board_driversClose();
}

static void test_nand_flash_dac_dma(void *args)
{
    int32_t retVal;
    OSPI_Handle ospiHandle = gOspiHandle[CONFIG_OSPI0];

    retVal = Board_driversOpen();
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    // retVal = Flash_reset(gFlashHandle[CONFIG_FLASH0]);
    // TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    OSPI_enableDacMode(ospiHandle);
    nand_set_dma(TRUE);

    DebugP_log("[NAND DAC DMA] DAC=%u DMA=1\r\n", OSPI_isDacEnable(ospiHandle));

    nand_run_perf_test(TEST_NAND_PERF_BLK_START, "DAC-DMA");

    nand_set_dma(FALSE);
    Board_driversClose();
}

static void test_nand_flash_indac_cpu(void *args)
{
    int32_t retVal;
    OSPI_Handle ospiHandle = gOspiHandle[CONFIG_OSPI0];

    retVal = Board_driversOpen();
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    // retVal = Flash_reset(gFlashHandle[CONFIG_FLASH0]);
    // TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    OSPI_disableDacMode(ospiHandle);
    nand_set_dma(FALSE);

    DebugP_log("[NAND INDAC CPU] DAC=%u DMA=0\r\n", OSPI_isDacEnable(ospiHandle));

    nand_run_perf_test(TEST_NAND_PERF_BLK_START, "INDAC-CPU");

    OSPI_enableDacMode(ospiHandle);
    Board_driversClose();
}

static void test_nand_flash_indac_dma(void *args)
{
    int32_t retVal;
    OSPI_Handle ospiHandle = gOspiHandle[CONFIG_OSPI0];

    retVal = Board_driversOpen();
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    // retVal = Flash_reset(gFlashHandle[CONFIG_FLASH0]);
    // TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    OSPI_disableDacMode(ospiHandle);
    nand_set_dma(TRUE);

    DebugP_log("[NAND INDAC DMA] DAC=%u DMA=1\r\n", OSPI_isDacEnable(ospiHandle));

    nand_run_perf_test(TEST_NAND_PERF_BLK_START, "INDAC-DMA");

    nand_set_dma(FALSE);
    OSPI_enableDacMode(ospiHandle);
    Board_driversClose();
}

static void test_nand_flash_indac_fullpage(void *args)
{
    int32_t retVal = SystemP_SUCCESS;
    uint32_t blk, offset, page;
    OSPI_Handle ospiHandle = gOspiHandle[CONFIG_OSPI0];

    retVal = Board_driversOpen();
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    // retVal = Flash_reset(gFlashHandle[CONFIG_FLASH0]);
    // TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    OSPI_disableDacMode(ospiHandle);

    DebugP_log("[NAND INDAC Fullpage] DAC=%u\r\n", OSPI_isDacEnable(ospiHandle));

    Flash_blkPageToOffset(gFlashHandle[CONFIG_FLASH0], &offset, TEST_NAND_INDAC_BLK, 0U);
    Flash_offsetToBlkPage(gFlashHandle[CONFIG_FLASH0], offset, &blk, &page);
    retVal = Flash_eraseBlk(gFlashHandle[CONFIG_FLASH0], blk);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    for(uint32_t i = 0U; i < TEST_FLASH_TX_BUF_SIZE; i++)
    {
        gFlashTestTxBuf[i] = (uint8_t)(i % 256U);
        gFlashTestRxBuf[i] = 0U;
    }

    retVal = Flash_write(gFlashHandle[CONFIG_FLASH0], offset, gFlashTestTxBuf, TEST_FLASH_TX_BUF_SIZE);
    if(SystemP_SUCCESS != retVal)
    {
        DebugP_log("[NAND INDAC Fullpage] Flash_write failed at offset 0x%X\r\n", offset);
    }
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    retVal = Flash_read(gFlashHandle[CONFIG_FLASH0], offset, gFlashTestRxBuf, TEST_FLASH_TX_BUF_SIZE);
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    for(uint32_t i = 0U; i < TEST_FLASH_TX_BUF_SIZE; i++)
    {
        if(gFlashTestRxBuf[i] != gFlashTestTxBuf[i])
        {
            retVal = SystemP_FAILURE;
            break;
        }
    }
    TEST_ASSERT_EQUAL_INT32(SystemP_SUCCESS, retVal);

    OSPI_enableDacMode(ospiHandle);
    Board_driversClose();
}

#endif /* SOC_AM263PX || SOC_AM261X */