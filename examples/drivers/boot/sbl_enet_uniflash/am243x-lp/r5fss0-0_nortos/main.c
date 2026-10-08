/*
 *  Copyright (C) 2025-2026 Texas Instruments Incorporated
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

#include <stdint.h>

#include "ti_drivers_open_close.h"
#include "ti_board_open_close.h"

#include <drivers/bootloader.h>
#include <drivers/bootloader/bootloader_uniflash/bootloader_uniflash.h>

#include "sbl_enet.h"

/* MMCSD is not available with AM243-lp. Dummy variable is added to enable build for AM243-lp */
#include <drivers/mmcsd.h>
MMCSD_Config gMmcsdConfig[1];
uint32_t gMmcsdConfigNum;

#define BOOTLOADER_MAX_FILE_SIZE        (0x100000U) 
#define BOOTLOADER_VERIFY_MAX_SIZE      (32U * 1024U)

uint8_t gFlashFileBuf[BOOTLOADER_MAX_FILE_SIZE]     __attribute__((aligned(128), section(".bss.filebuf")));
uint8_t gFlashVerifyBuf[BOOTLOADER_VERIFY_MAX_SIZE] __attribute__((aligned(128), section(".bss.sbl_scratch")));

void loop_forever(void)
{
    volatile uint32_t loop = 1;
    while(loop)
        ;
}

int main(void)
{
    int32_t status = SystemP_SUCCESS;

    Bootloader_socWaitForFWBoot();
    
    System_init();
    
    Bootloader_socOpenFirewalls();

    Bootloader_socNotifyFirewallOpen();

    Drivers_open();

    status = Board_driversOpen();
    DebugP_assert(status == SystemP_SUCCESS);

    DebugP_log("----------------- EnetSBL started -------------------\r\n");

    memset(gFlashFileBuf,0,sizeof(gFlashFileBuf));

    if(status == SystemP_SUCCESS)
    {
        uint32_t fileSize = 0U;
        bool done = false;
        Bootloader_UniflashConfig uniflashConfig;
        Bootloader_UniflashResponseHeader respHeader;

        status = EnetSBL_setup();
        DebugP_assert(status == SystemP_SUCCESS);

        if(status == ENET_SOK)
        {
            /* Send ACK packet to let host know that EVM is linked up */
            respHeader.magicNumber = ENETSBL_HEADER_MGC_NUMBER;
            respHeader.statusCode = ENETSBL_HEADER_ACK;
            EnetSBL_txReply((uint8_t *)&respHeader);
        }
        else if(status == ENET_ETIMEOUT)
        {
            DebugP_log("[ ENETSBL] Enet Driver Set-up failed\r\n");
            done = true;
            status = SystemP_TIMEOUT;
        }
        
        while(!done)
        {
            DebugP_log("[ ENETSBL] Waiting for Appimage\r\n");
            status = EnetSBL_receiveAppimage(gFlashFileBuf, BOOTLOADER_MAX_FILE_SIZE, &fileSize);

            if(fileSize >= BOOTLOADER_MAX_FILE_SIZE)
            {
                /* Possible overflow, send error to host side */
                status = SystemP_FAILURE;

                respHeader.magicNumber = BOOTLOADER_UNIFLASH_RESP_HEADER_MAGIC_NUMBER;
                respHeader.statusCode  = BOOTLOADER_UNIFLASH_STATUSCODE_FLASH_ERROR;

                EnetSBL_txReply((uint8_t *)&respHeader);
            }

            if(status == SystemP_SUCCESS)
            {
                uniflashConfig.flashIndex    = CONFIG_FLASH0;
                uniflashConfig.buf           = gFlashFileBuf;
                uniflashConfig.bufSize       = 0; /* Actual fileSize will be parsed from the header */
                uniflashConfig.verifyBuf     = gFlashVerifyBuf;
                uniflashConfig.verifyBufSize = BOOTLOADER_VERIFY_MAX_SIZE;

                /* Process the flash commands and send back the result */
                Bootloader_uniflashProcessFlashCommands(&uniflashConfig, &respHeader);

                EnetSBL_txReply((uint8_t *)&respHeader);
            }
            else
            {
                done = true;
            }
        }

        EnetSBL_destruct();
    }

    Board_driversClose();

    Drivers_close();

    System_deinit();

    return 0;
}