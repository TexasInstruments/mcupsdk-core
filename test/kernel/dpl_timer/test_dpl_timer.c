/*
 *  Copyright (C) 2026 Texas Instruments Incorporated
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

/*
 *  DPL timer tests for ClockP_usleep timing consistency.
 *  Applicable to AM243x and AM64x only.
 */

#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <kernel/dpl/SystemP.h>
#include <kernel/dpl/DebugP.h>
#include <kernel/dpl/ClockP.h>
#include <kernel/dpl/CycleCounterP.h>

#include <drivers/soc.h>
#include <unity.h>
#include "ti_drivers_open_close.h"

#if defined (SOC_AM243X) || defined (SOC_AM64X)

/* Allowed overshoot over the requested duration, in ClockP ticks */
#define USLEEP_TEST_MAX_OVERSHOOT_TICKS   (2U)
/* ClockP_usleep works on ClockP_getTimeUsec() which has 1 usec resolution, so the real elapsed time
 * can be up to 1 usec shorter than requested */
#define USLEEP_TEST_RESOLUTION_USEC       (1U)

/* Test to check ClockP_usleep timing consistency when the sleep duration is not a multiple of usecPerTick */
void test_timerTimingConsistency(void *args)
{
    uint32_t cycleCount, sleepTimeInUs = 2500U;
    uint64_t curTime;

    DebugP_log("[DPL] Sleep for %d usecs ... \r\n", sleepTimeInUs);

    CycleCounterP_reset(); /* enable and reset CPU cycle counter */

    curTime = ClockP_getTimeUsec(); /* time as measured by the timer associated with ClockP */
    cycleCount = CycleCounterP_getCount32();

    ClockP_usleep(sleepTimeInUs);

    cycleCount = CycleCounterP_getCount32() - cycleCount; /* no overflow expected for this short duration */
    curTime = ClockP_getTimeUsec() - curTime;

    DebugP_log("[DPL] Sleep ... DONE (Measured time = %d usecs, CPU cycles = %d ) !!!\r\n",
        (uint32_t)curTime, cycleCount);

    /* Sleep must never return earlier than requested */
    TEST_ASSERT_TRUE(curTime >= sleepTimeInUs);
}

#if defined (OS_FREERTOS)
/* Before the scheduler is started there is no running task, so ClockP_usleep must not reach vTaskDelay().
 * Hence only durations below one tick (1000 usecs) are used here, these are served by busy waiting. */
static const uint32_t gPreSchedulerTestUs[] = {100U, 500U, 900U};
#define PRE_SCHEDULER_NUM_CASES   (sizeof(gPreSchedulerTestUs) / sizeof(gPreSchedulerTestUs[0]))

/* Elapsed CPU cycles for each duration */
static uint32_t gPreSchedulerCycles[PRE_SCHEDULER_NUM_CASES];
static uint32_t gPreSchedulerDone = 0U;

/* Measures ClockP_usleep before the scheduler is started. This is called from main() after
 * System_init() and Board_init() and before vTaskStartScheduler(), see the main.c template
 * test/kernel/dpl_timer/.project/templates.
 * Interrupts are not enabled at this point, so the ClockP tick ISR does not run and ClockP_getTimeUsec()
 * is not a reliable time base for the measurement. The CPU cycle counter is used instead.
 * Nothing is logged here since the console UART is opened only later in test_main().
 * The results are validated by test_usleepPreScheduler() once the scheduler is running. */
void test_usleepPreSchedulerRun(void)
{
    uint32_t i;
    uint32_t startCycles;

    CycleCounterP_reset(); /* enable and reset CPU cycle counter */

    for (i = 0U; i < PRE_SCHEDULER_NUM_CASES; i++)
    {
        startCycles = CycleCounterP_getCount32();
        ClockP_usleep(gPreSchedulerTestUs[i]);
        gPreSchedulerCycles[i] = CycleCounterP_getCount32() - startCycles; /* no overflow expected for this short duration */
    }
    gPreSchedulerDone = 1U;
}

/* Validate the ClockP_usleep measurements taken before the scheduler was started */
void test_usleepPreScheduler(void *args)
{
    uint32_t i;
    uint64_t cyclesPerUsec = SOC_getSelfCpuClk() / 1000000U;
    uint64_t minCycles, maxCycles;

    TEST_ASSERT_EQUAL_UINT32(1U, gPreSchedulerDone);

    for (i = 0U; i < PRE_SCHEDULER_NUM_CASES; i++)
    {
        minCycles = ((uint64_t)gPreSchedulerTestUs[i] - USLEEP_TEST_RESOLUTION_USEC) * cyclesPerUsec;
        maxCycles = ((uint64_t)gPreSchedulerTestUs[i] +
                        ClockP_ticksToUsec(USLEEP_TEST_MAX_OVERSHOOT_TICKS)) * cyclesPerUsec;

        DebugP_log("[DPL] pre-scheduler usleep(%d) -> %d cycles (expected %d to %d)\r\n",
            gPreSchedulerTestUs[i], gPreSchedulerCycles[i], (uint32_t)minCycles, (uint32_t)maxCycles);

        /* Must not return early (beyond timer resolution), and must not oversleep by more than a couple of ticks */
        TEST_ASSERT_TRUE(gPreSchedulerCycles[i] >= minCycles);
        TEST_ASSERT_TRUE(gPreSchedulerCycles[i] <= maxCycles);
    }
}
#endif /* OS_FREERTOS */

#endif /* SOC_AM243X || SOC_AM64X */

void setUp(void)
{
}

void tearDown(void)
{
}

void test_main(void *args)
{
    /* Open drivers to open the UART driver for console */
    Drivers_open();

    UNITY_BEGIN();

#if defined (SOC_AM243X) || defined (SOC_AM64X)
    RUN_TEST(test_timerTimingConsistency, 16112, NULL);
    #if defined (OS_FREERTOS)
    RUN_TEST(test_usleepPreScheduler, 16113, NULL);
    #endif
#endif /* SOC_AM243X || SOC_AM64X */

    UNITY_END();

    Drivers_close();
}
