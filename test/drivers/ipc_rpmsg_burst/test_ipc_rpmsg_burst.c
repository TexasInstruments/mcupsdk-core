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
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <kernel/dpl/ClockP.h>
#include <kernel/dpl/DebugP.h>
#include <drivers/ipc_notify.h>
#include <drivers/ipc_rpmsg.h>
#include "ti_drivers_open_close.h"
#include "ti_board_open_close.h"

/* This test is to verify the fix for RPMessage ISR hang when freeQ is exhausted.
 *
 * Main core exchanges TestIpc_msgEchoCount echo messages with remote core to confirm
 * normal IPC operation. Remote core then sleeps TEST_SLEEP_SEC seconds to simulate
 * a stalled core. While remote core sleeps, main core bursts TEST_BURST_COUNT messages
 * to fill the VRING and exhaust the freeQ.
 *
 * Without fix: Remote core ISR spins forever, no output after the sleep log.
 * With fix:    Remote core drains all burst messages after waking up.
 *
 * NOTE: Set RPMESSAGE_MAX_LOCAL_MSG_OBJ=4 in ipc_rpmsg_priv.h before running.
 * Restore to default (16) after validation.
 */

/* Number of burst messages main core sends to each sleeping remote core.
 * Must exceed RPMESSAGE_MAX_LOCAL_MSG_OBJ (reduced to 4 in ipc_vring_priv.h
 * for this test) to trigger freeQ exhaustion. */
#define TEST_BURST_COUNT    (20u)

/* Seconds each remote core sleeps in Phase 2 to simulate a stalled core. */
#define TEST_SLEEP_SEC      (40u)

/* number of iterations of message exchange to do */
uint32_t TestIpc_msgEchoCount = 100000u;

static RPMessage_Object TestIpc_recvMsgObject;

#if defined(SOC_AM64X)
/* main core that starts the message exchange */
uint32_t TestIpc_mainCoreId = CSL_CORE_ID_A53SS0_0;
/* remote cores that echo messages from main core, make sure to NOT list main core in this list */
uint32_t TestIpc_remoteCoreId[] = {
    CSL_CORE_ID_M4FSS0_0,
    CSL_CORE_ID_R5FSS0_0,
    CSL_CORE_ID_R5FSS0_1,
    CSL_CORE_ID_R5FSS1_0,
    CSL_CORE_ID_R5FSS1_1,
    CSL_CORE_ID_MAX /* this value indicates the end of the array */
};
#endif


#if defined (SOC_AM261X)
/* main core that checks the test pass/fail */
uint32_t TestIpc_mainCoreId = CSL_CORE_ID_R5FSS0_0;
/* All cores that participate in the IPC */
uint32_t TestIpc_remoteCoreId[] = {
    CSL_CORE_ID_R5FSS0_1,
    CSL_CORE_ID_MAX /* this value indicates the end of the array */
};
#endif


#if defined(SOC_AM263X) || defined (SOC_AM263PX)
/* main core that checks the test pass/fail */
uint32_t TestIpc_mainCoreId = CSL_CORE_ID_R5FSS0_0;
/* All cores that participate in the IPC */
uint32_t TestIpc_remoteCoreId[] = {
    CSL_CORE_ID_R5FSS0_1,
    CSL_CORE_ID_R5FSS1_0,
    CSL_CORE_ID_R5FSS1_1,
    CSL_CORE_ID_MAX /* this value indicates the end of the array */
};
#endif
/*
 * Remote core service end point
 *
 * pick any unique value on that core between 0..RPMESSAGE_MAX_LOCAL_ENDPT-1
 * the value need not be unique across cores
 */
uint16_t gRemoteServiceEndPt = 13u;

/* maximum size that message can have in this example */
#define MAX_MSG_SIZE        (64u)

/* Main core ack reply end point
 *
 * pick any unique value on that core between 0..RPMESSAGE_MAX_LOCAL_ENDPT-1
 * the value need not be unique across cores
 */
#define MAIN_CORE_ACK_REPLY_END_PT  (12U)

/* RPMessage_Object MUST be global or static */
RPMessage_Object gAckReplyMsgObject;

void TestIpc_mainCoreStart(void)
{
    RPMessage_CreateParams createParams;
    uint32_t msg, i, numRemoteCores;
    uint32_t burstDelay=0;
    uint64_t curTime;
    char msgBuf[MAX_MSG_SIZE];
    int32_t status;
    uint16_t remoteCoreId, remoteCoreEndPt, msgSize;

    RPMessage_CreateParams_init(&createParams);
    createParams.localEndPt = MAIN_CORE_ACK_REPLY_END_PT;
    status = RPMessage_construct(&gAckReplyMsgObject, &createParams);
    DebugP_assert(status==SystemP_SUCCESS);

    numRemoteCores = 0;
    for(i=0; TestIpc_remoteCoreId[i]!=CSL_CORE_ID_MAX; i++)
    {
        numRemoteCores++;
    }

    /* wait for all cores to be ready */
    IpcNotify_syncAll(SystemP_WAIT_FOREVER);

    ClockP_usleep(500*1000); /* wait for log messages from remote cores to be flushed, otherwise this delay is not needed */

    DebugP_log("[IPC RPMSG] Message exchange started by main core !!!\r\n");

    curTime = ClockP_getTimeUsec();

    for(msg=0; msg<TestIpc_msgEchoCount; msg++)
    {
        snprintf(msgBuf, MAX_MSG_SIZE-1, "%" PRIu32, msg);
        msgBuf[MAX_MSG_SIZE-1] = 0;
        msgSize = strlen(msgBuf) + 1; /* count the terminating char as well */

        /* send the same messages to all cores */
        for(i=0; TestIpc_remoteCoreId[i]!=CSL_CORE_ID_MAX; i++ )
        {
            status = RPMessage_send(
                msgBuf, msgSize,
                TestIpc_remoteCoreId[i], gRemoteServiceEndPt,
                RPMessage_getLocalEndPt(&gAckReplyMsgObject),
                SystemP_WAIT_FOREVER);
            DebugP_assert(status==SystemP_SUCCESS);
        }
        /* wait for response from all cores */
        for(i=0; TestIpc_remoteCoreId[i]!=CSL_CORE_ID_MAX; i++ )
        {
            /* set 'msgSize' to size of recv buffer,
            * after return `msgSize` contains actual size of valid data in recv buffer
            */
            msgSize = sizeof(msgBuf);
            status = RPMessage_recv(&gAckReplyMsgObject,
                msgBuf, &msgSize,
                &remoteCoreId, &remoteCoreEndPt,
                SystemP_WAIT_FOREVER);
            DebugP_assert(status==SystemP_SUCCESS);
        }
    }

    curTime = ClockP_getTimeUsec() - curTime;

    DebugP_log("[IPC RPMSG] All messages received by main core from %d remote cores !!!\r\n", numRemoteCores);
    DebugP_log("[IPC RPMSG] Messages sent to each core = %d \r\n", TestIpc_msgEchoCount);
    DebugP_log("[IPC RPMSG] Number of remote cores = %d \r\n", numRemoteCores);
    DebugP_log("[IPC RPMSG] Total execution time = %d usecs\r\n", curTime);
    DebugP_log("[IPC RPMSG] One way message latency = %d nsec\r\n",
        (uint32_t)(curTime*1000u/(TestIpc_msgEchoCount*numRemoteCores*2)));

    while(burstDelay < TEST_BURST_COUNT)
    {
        status = RPMessage_send(
            msgBuf, msgSize,
            TestIpc_remoteCoreId[0], gRemoteServiceEndPt,
            RPMessage_getLocalEndPt(&gAckReplyMsgObject),
            SystemP_WAIT_FOREVER);
        DebugP_assert(status==SystemP_SUCCESS);
        DebugP_log("[IPC RPMSG] Burst msg %u / %u sent to remote core\r\n", burstDelay + 1u, TEST_BURST_COUNT);
        burstDelay+=1;
    }

    RPMessage_destruct(&gAckReplyMsgObject);
    DebugP_log("\nAll tests have passed!!\r\n");
}

void TestIpc_remoteCoreStart(void)
{
    int32_t status;
    RPMessage_CreateParams createParams;
    char recvMsg[MAX_MSG_SIZE];
    uint16_t recvMsgSize, remoteCoreId, remoteCoreEndPt;

    RPMessage_CreateParams_init(&createParams);
    createParams.localEndPt = gRemoteServiceEndPt;
    status = RPMessage_construct(&TestIpc_recvMsgObject, &createParams);
    DebugP_assert(status==SystemP_SUCCESS);

    /* wait for all cores to be ready */
    IpcNotify_syncAll(SystemP_WAIT_FOREVER);

    DebugP_log("[IPC RPMSG] Remote Core waiting for messages from main core ... !!!\r\n");

    /* wait for messages forever in a loop */
    while(TestIpc_msgEchoCount)
    {
        /* set 'recvMsgSize' to size of recv buffer,
        * after return `recvMsgSize` contains actual size of valid data in recv buffer
        */
        recvMsgSize = sizeof(recvMsg);
        status = RPMessage_recv(&TestIpc_recvMsgObject,
            recvMsg, &recvMsgSize,
            &remoteCoreId, &remoteCoreEndPt,
            SystemP_WAIT_FOREVER);
        DebugP_assert(status==SystemP_SUCCESS);

        /* send ack to sender CPU at the sender end point */
        status = RPMessage_send(
            recvMsg, recvMsgSize,
            remoteCoreId, remoteCoreEndPt,
            RPMessage_getLocalEndPt(&TestIpc_recvMsgObject),
            SystemP_WAIT_FOREVER);
        DebugP_assert(status==SystemP_SUCCESS);
        TestIpc_msgEchoCount-=1;
    }
    /* The last core in the remoteCoreId array is the one that sleeps and tests the burst handling */
    if(IpcNotify_getSelfCoreId() == TestIpc_remoteCoreId[0])
    {
        DebugP_log(" Sleeping for sometime \n");
        ClockP_sleep(40);
        while(1)
        {
            status = RPMessage_recv(&TestIpc_recvMsgObject,
            recvMsg, &recvMsgSize,
            &remoteCoreId, &remoteCoreEndPt,
            SystemP_WAIT_FOREVER);
            DebugP_log("[IPC RPMSG] Processed message after wait ... !!!\r\n");
        }
    }
}

void ipc_rpmsg_main(void *args)
{
    Drivers_open();
    Board_driversOpen();

    if(IpcNotify_getSelfCoreId()==TestIpc_mainCoreId)
    {
        TestIpc_mainCoreStart();
    }
    else
    {
        TestIpc_remoteCoreStart();
    }

    Board_driversClose();
    /* We dont close drivers to let the UART driver remain open and flush any pending messages to console */
    /* Drivers_close(); */
}
