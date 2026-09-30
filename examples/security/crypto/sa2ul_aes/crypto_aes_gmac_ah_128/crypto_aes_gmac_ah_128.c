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

/* This example demonstrates AES-128 GMAC AH (IPSec Authentication Header): authentication-only, no payload encryption. */

#include <string.h>
#include <kernel/dpl/DebugP.h>
#include "ti_drivers_config.h"
#include "ti_drivers_open_close.h"
#include "ti_board_open_close.h"

/* Aes key length */
#define APP_CRYPTO_AES_GMAC_AH_128_KEY_LENGTH        (16U)
/* Aes IV (96-bit nonce) length */
#define APP_CRYPTO_AES_GMAC_AH_128_IV_LENGTH         (12U)
/* Aes ghash zero array length */
#define APP_CRYPTO_AES_GMAC_AH_128_ZEROARRAY_LENGTH  (16U)
/* Aes AAD length */
#define APP_CRYPTO_AES_GMAC_AH_128_AAD_LENGTH        (32U)
/* Aes Authentication tag (AUTHTAG) length */
#define APP_CRYPTO_AES_GMAC_AH_128_AUTHTAG_LENGTH    (16U)

/* The AES algorithm encrypts and decrypts data in blocks of 128 bits. It can do this using 128-bit or 256-bit keys */
static uint8_t gCryptoAesGmacAh128Key[APP_CRYPTO_AES_GMAC_AH_128_KEY_LENGTH] =
{
    0x19, 0xfe, 0x83, 0xfc, 0x68, 0xc1, 0x05, 0xcb,
    0xcf, 0xc9, 0x85, 0x41, 0xe7, 0x3f, 0x5d, 0xa0
};

/* Initialization vector (IV) is an arbitrary number that can be used along with a secret key for data encryption/decryption. */
static uint8_t gCryptoAesGmacAh128Iv[APP_CRYPTO_AES_GMAC_AH_128_IV_LENGTH] =
{
    0xda, 0xfe, 0xc0, 0x0a, 0x9c, 0x07, 0x32, 0x12,
    0xb2, 0x56, 0x1e, 0x32
};

static uint8_t gZeroArray[APP_CRYPTO_AES_GMAC_AH_128_ZEROARRAY_LENGTH] =
{
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

/* Additional Authenticated Data (AAD) is authenticated but not encrypted. For GMAC AH, the complete AAD is transferred via DMA. */
static uint8_t gCryptoAesGmacAh128Aad[APP_CRYPTO_AES_GMAC_AH_128_AAD_LENGTH] __attribute__ ((aligned (SA2UL_CACHELINE_ALIGNMENT))) =
{
    0x70, 0x54, 0xe1, 0xc4, 0xc9, 0x16, 0x77, 0xa7,
    0xdc, 0x88, 0xc7, 0xec, 0xfa, 0x78, 0x4d, 0x98,
    0xbd, 0xb1, 0x15, 0x04, 0x95, 0xb3, 0xee, 0x6d,
    0xda, 0x0e, 0xb9, 0x73, 0xb2, 0x22, 0x93, 0x55
};

/* Test AES GMAC AH AUTHTAG (authentication tag) */
static const uint8_t gCryptoAesGmacAh128TestAuthTag[APP_CRYPTO_AES_GMAC_AH_128_AUTHTAG_LENGTH] =
{
    0xbb, 0x1a, 0xbe, 0x02, 0x79, 0x11, 0x19, 0x62,
    0xf4, 0xea, 0x1e, 0x3c, 0x77, 0xe2, 0x1d, 0x68
};

/* GMAC AH output buf (DMA destination, unused result) */
uint8_t     gCryptoAesGmacAh128OutputBuf[APP_CRYPTO_AES_GMAC_AH_128_AAD_LENGTH] __attribute__ ((aligned (SA2UL_CACHELINE_ALIGNMENT)));
/* GHASH generated */
uint8_t     gHash[SA2UL_GHASH_LENGTH_BYTES] __attribute__ ((aligned (SA2UL_CACHELINE_ALIGNMENT)));

/* Context memory */
Crypto_Context gCryptoAesGmacAh128Context __attribute__ ((aligned (SA2UL_CACHELINE_ALIGNMENT)));

/* Context Object */
SA2UL_ContextObject  gSa2ulCtxObj __attribute__ ((aligned (SA2UL_CACHELINE_ALIGNMENT)));

void crypto_aes_gmac_ah_128(void *args)
{
    int32_t             status;
    Crypto_Handle       aesHandle;
    SA2UL_ContextParams ctxParams;

    Drivers_open();
    Board_driversOpen();

    DebugP_log("[CRYPTO] AES GMAC-AH-128 example started ...\r\n");

    aesHandle = Crypto_open(&gCryptoAesGmacAh128Context);
    DebugP_assert(aesHandle != NULL);

    /* Configure secure context for generating GHASH */
    memset(&ctxParams, 0, sizeof(ctxParams));
    ctxParams.opType       = SA2UL_OP_ENC;
    ctxParams.encAlg       = SA2UL_ENC_ALG_AES;
    ctxParams.encMode      = SA2UL_ENC_MODE_ECB;
    ctxParams.encKeySize   = SA2UL_ENC_KEYSIZE_128;
    ctxParams.encDirection = SA2UL_ENC_DIR_ENCRYPT;
    (void) memcpy( &ctxParams.key[0], &gCryptoAesGmacAh128Key[0], APP_CRYPTO_AES_GMAC_AH_128_KEY_LENGTH);
    ctxParams.inputLen = sizeof(gZeroArray);
    gSa2ulCtxObj.totalLengthInBytes = sizeof(gZeroArray);

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAh128Context.drvHandle, &gSa2ulCtxObj, &ctxParams);
    DebugP_assert(SystemP_SUCCESS == status);

    /* Perform cache writeback */
    CacheP_wb(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);
    CacheP_inv(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);

    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gZeroArray[0], sizeof(gZeroArray), gHash);
    DebugP_assert(SystemP_SUCCESS == status);

    /* Function to free secure context configuration*/
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    DebugP_assert(SystemP_SUCCESS == status);

    /* Configure secure context for AES GMAC AH. The complete AAD is transferred via DMA;
     * ctxParams.aad is left zeroed and ctxParams.aadLen sets Len(A) in the GHASH length block. */
    memset(&ctxParams, 0, sizeof(ctxParams));
    ctxParams.opType       = SA2UL_OP_ENC;
    ctxParams.encAlg       = SA2UL_ENC_ALG_AES;
    ctxParams.encMode      = SA2UL_ENC_MODE_GMAC_AH;
    ctxParams.encKeySize   = SA2UL_ENC_KEYSIZE_128;
    ctxParams.encDirection = SA2UL_ENC_DIR_ENCRYPT;
    ctxParams.aadLen       = APP_CRYPTO_AES_GMAC_AH_128_AAD_LENGTH;
    /* Use the gHash generated by the ECB encryption as the Galois key for AES GMAC AH */
    (void) memcpy(ctxParams.ghash, (uint8_t*)gHash, SA2UL_GHASH_LENGTH_BYTES);
    (void) memcpy(ctxParams.iv, gCryptoAesGmacAh128Iv, APP_CRYPTO_AES_GMAC_AH_128_IV_LENGTH);
    (void) memcpy( &ctxParams.key[0], &gCryptoAesGmacAh128Key[0], APP_CRYPTO_AES_GMAC_AH_128_KEY_LENGTH);
    ctxParams.inputLen = APP_CRYPTO_AES_GMAC_AH_128_AAD_LENGTH;
    gSa2ulCtxObj.totalLengthInBytes = APP_CRYPTO_AES_GMAC_AH_128_AAD_LENGTH;

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAh128Context.drvHandle, &gSa2ulCtxObj, &ctxParams);
    DebugP_assert(SystemP_SUCCESS == status);

    /* Perform cache writeback */
    CacheP_wb(gCryptoAesGmacAh128Aad, sizeof(gCryptoAesGmacAh128Aad), CacheP_TYPE_ALLD);
    CacheP_inv(gCryptoAesGmacAh128Aad, sizeof(gCryptoAesGmacAh128Aad), CacheP_TYPE_ALLD);

    /* Function to transfer AAD and receive the GMAC AH output */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gCryptoAesGmacAh128Aad[0], sizeof(gCryptoAesGmacAh128Aad), gCryptoAesGmacAh128OutputBuf);
    DebugP_assert(SystemP_SUCCESS == status);

    /* Function to free secure context configuration*/
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    DebugP_assert(SystemP_SUCCESS == status);

    /* Close AES instance */
    status = Crypto_close(aesHandle);
    DebugP_assert(SystemP_SUCCESS == status);

    /* Comparing computed AUTHTAG with expected test AUTHTAG */
    if(memcmp(gSa2ulCtxObj.computedHash, gCryptoAesGmacAh128TestAuthTag, APP_CRYPTO_AES_GMAC_AH_128_AUTHTAG_LENGTH) != 0)
    {
        DebugP_log("[CRYPTO] AES GMAC-AH-128 example failed!!\r\n");
    }
    else
    {
        DebugP_log("[CRYPTO] AES GMAC-AH-128 example completed!!\r\n");
        DebugP_log("All tests have passed!!\r\n");
    }

    Board_driversClose();
    Drivers_close();

    return;
}
