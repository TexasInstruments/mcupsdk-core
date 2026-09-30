/*
 * Copyright (C) 2025 Texas Instruments Incorporated
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 *   Redistributions of source code must retain the above copyright
 *   notice, this list of conditions and the following disclaimer.
 *
 *   Redistributions in binary form must reproduce the above copyright
 *   notice, this list of conditions and the following disclaimer in the
 *   documentation and/or other materials provided with the
 *   distribution.
 *
 *   Neither the name of Texas Instruments Incorporated nor the names of
 *   its contributors may be used to endorse or promote products derived
 *   from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/* This test demonstrates the HW implementation of AES GMAC AH (IPSec Authentication Header) */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <unity.h>
#include <drivers/soc.h>
#include <kernel/dpl/DebugP.h>
#include <kernel/dpl/CycleCounterP.h>
#include "ti_drivers_config.h"
#include "ti_drivers_open_close.h"
#include "ti_board_open_close.h"

/* Supported Operations */
#define APP_OPERATION_GHASH             (0U)
#define APP_OPERATION_GMAC_AH_GEN       (1U)

/* Supported Key length*/
#define APP_CRYPTO_AES_GMAC_AH_128      (128U)
#define APP_CRYPTO_AES_GMAC_AH_256      (256U)

/* Aes max key length*/
#define APP_CRYPTO_AES_GMAC_AH_128_MAXKEY_LENGTH          (16U)
/* Aes key length in bits*/
#define APP_CRYPTO_AES_GMAC_AH_128_KEY_LENGTH_IN_BITS     (128U)
/* Aes max key length*/
#define APP_CRYPTO_AES_GMAC_AH_256_MAX_KEY_LENGTH         (32U)
/* Aes key length in bits*/
#define APP_CRYPTO_AES_GMAC_AH_256_KEY_LENGTH_IN_BITS     (256U)
/* Aes max IV length*/
#define APP_CRYPTO_AES_GMAC_AH_MAXIV_LENGTH               (12U)
/* Aes ghash zero array length */
#define APP_CRYPTO_AES_GMAC_AH_ZEROARRAY_LENGTH           (16U)
/* Aes Authentication tag length*/
#define APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH             (16U)
/* Aes 32k buf length*/
#define TEST_CRYPTO_AES_HW_TEST_32K_BUF_LEN               (32768U)
/* Aes 16k buf length*/
#define TEST_CRYPTO_AES_HW_TEST_16K_BUF_LEN               (16384U)
/* Aes 8k buf length*/
#define TEST_CRYPTO_AES_HW_TEST_8K_BUF_LEN                (8192U)
/* Aes 4k buf length*/
#define TEST_CRYPTO_AES_HW_TEST_4K_BUF_LEN                (4096U)
/* Aes 2k buf length*/
#define TEST_CRYPTO_AES_HW_TEST_2K_BUF_LEN                (2048U)
/* Aes 1k buf length*/
#define TEST_CRYPTO_AES_HW_TEST_1K_BUF_LEN                (1024U)
/* Aes 512b buf length*/
#define TEST_CRYPTO_AES_HW_TEST_512B_BUF_LEN              (512U)
/* Total number of Test case*/
#define TEST_CRYPTO_AES_TEST_CASES_COUNT                  (28U)

/* The AES encryption algorithm encrypts and decrypts data in blocks of 128 bits. It can do this using 128-bit, 192-bit, or 256-bit keys */
static uint8_t gCryptoAesGmacAh128Key[APP_CRYPTO_AES_GMAC_AH_128_MAXKEY_LENGTH] =
{
    0x46, 0x2a, 0xe2, 0x70, 0x87, 0xf5, 0xd9, 0x91,
    0x8d, 0x63, 0x7a, 0x88, 0xb1, 0xa0, 0xe9, 0x5f
};

/* The AES encryption algorithm encrypts and decrypts data in blocks of 128 bits. It can do this using 128-bit, 192-bit, or 256-bit keys */
static uint8_t gCryptoAesGmacAh256Key[APP_CRYPTO_AES_GMAC_AH_256_MAX_KEY_LENGTH] =
{
    0xaa, 0x62, 0x25, 0x69, 0x9a, 0x9a, 0x68, 0x34,
    0xfb, 0xc8, 0x6f, 0x15, 0x95, 0xc7, 0x0c, 0xa4,
    0x5b, 0xda, 0x78, 0x47, 0x6e, 0xf2, 0x40, 0x64,
    0xcf, 0xbd, 0xc6, 0x4e, 0x09, 0xba, 0xc7, 0x62
};

/* initialization vector (IV) is an arbitrary number that can be used along with a secret key for data encryption/decryption. */
static uint8_t gCryptoAesGmacAhIv[APP_CRYPTO_AES_GMAC_AH_MAXIV_LENGTH] =
{
    0xe3, 0x10, 0x6c, 0x6d, 0x40, 0xf1, 0x2c, 0x87,
    0xc1, 0x30, 0xc1, 0x46
};

static uint8_t gZeroArray[APP_CRYPTO_AES_GMAC_AH_ZEROARRAY_LENGTH] =
{
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

/* Expected GMAC tag for test_aes_gmac_ah128_32kBuf (32KB zero AAD) */
static const uint8_t gExpectedGmacAh128_32kTag[APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH] =
{
    0x23, 0x08, 0xa3, 0xd2, 0x18, 0x52, 0x69, 0xf4,
    0x35, 0x02, 0x45, 0xb7, 0x3f, 0xdc, 0x98, 0xfc
};

/* Expected GMAC tag for test_aes_gmac_ah128_16kBuf (16KB zero AAD) */
static const uint8_t gExpectedGmacAh128_16kTag[APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH] =
{
    0x25, 0x40, 0x53, 0xe2, 0xe7, 0x8d, 0xdf, 0x0b,
    0xe4, 0x5b, 0x98, 0x4d, 0xbf, 0xe3, 0x36, 0x69
};

/* Expected GMAC tag for test_aes_gmac_ah128_8kBuf (8KB zero AAD) */
static const uint8_t gExpectedGmacAh128_8kTag[APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH] =
{
    0xc7, 0x64, 0x2b, 0xfa, 0x98, 0x62, 0x04, 0x74,
    0x0c, 0xf7, 0x76, 0xb0, 0xff, 0xfc, 0xe1, 0x23
};

/* Expected GMAC tag for test_aes_gmac_ah128_4kBuf (4KB zero AAD) */
static const uint8_t gExpectedGmacAh128_4kTag[APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH] =
{
    0xb6, 0x76, 0x17, 0xf6, 0xa7, 0x95, 0xe9, 0xcb,
    0xf8, 0xa1, 0x01, 0xce, 0x5f, 0xf3, 0x0a, 0x86
};

/* Expected GMAC tag for test_aes_gmac_ah128_2kBuf (2KB zero AAD) */
static const uint8_t gExpectedGmacAh128_2kTag[APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH] =
{
    0x6f, 0xff, 0x09, 0xf0, 0xb8, 0x6e, 0x1f, 0x14,
    0x02, 0x8a, 0x3a, 0x71, 0x0f, 0xf4, 0xff, 0x54
};

/* Expected GMAC tag for test_aes_gmac_ah128_1kBuf (1KB zero AAD) */
static const uint8_t gExpectedGmacAh128_1kTag[APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH] =
{
    0x03, 0x3b, 0x86, 0xf3, 0xb7, 0x93, 0xe4, 0x7b,
    0xff, 0x9f, 0xa7, 0xae, 0xa7, 0xf7, 0x05, 0xbd
};

/* Expected GMAC tag for test_aes_gmac_ah128_512bBuf (512B zero AAD) */
static const uint8_t gExpectedGmacAh128_512bTag[APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH] =
{
    0xd4, 0x59, 0xc1, 0x72, 0x30, 0x6d, 0x19, 0xcc,
    0x01, 0x15, 0x69, 0x41, 0x73, 0xf6, 0xf8, 0xc9
};

/* Expected GMAC tag for test_aes_gmac_ah256_32kBuf (32KB zero AAD) */
static const uint8_t gExpectedGmacAh256_32kTag[APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH] =
{
    0xd5, 0x13, 0xca, 0xc7, 0x5b, 0xbb, 0x22, 0xb6,
    0xd7, 0xc4, 0xc8, 0x2b, 0x6b, 0x90, 0x2e, 0xad
};

/* Expected GMAC tag for test_aes_gmac_ah256_16kBuf (16KB zero AAD) */
static const uint8_t gExpectedGmacAh256_16kTag[APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH] =
{
    0x3b, 0x76, 0xfc, 0xfe, 0xb5, 0x20, 0x90, 0x45,
    0x18, 0x10, 0x4f, 0x90, 0x30, 0x50, 0x6a, 0xc7
};

/* Expected GMAC tag for test_aes_gmac_ah256_8kBuf (8KB zero AAD) */
static const uint8_t gExpectedGmacAh256_8kTag[APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH] =
{
    0x4c, 0x44, 0x67, 0xe2, 0x42, 0x6d, 0x49, 0x3c,
    0xff, 0xfa, 0x0c, 0x4d, 0x9d, 0xb0, 0x48, 0xf2
};

/* Expected GMAC tag for test_aes_gmac_ah256_4kBuf (4KB zero AAD) */
static const uint8_t gExpectedGmacAh256_4kTag[APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH] =
{
    0x96, 0xdd, 0x2a, 0x6c, 0x39, 0xcb, 0xa5, 0x80,
    0x0c, 0x0f, 0x2d, 0xa3, 0x4b, 0x40, 0x59, 0xe8
};

/* Expected GMAC tag for test_aes_gmac_ah256_2kBuf (2KB zero AAD) */
static const uint8_t gExpectedGmacAh256_2kTag[APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH] =
{
    0xfb, 0x91, 0x8c, 0xab, 0x04, 0x18, 0xd3, 0xde,
    0x75, 0xf5, 0xbd, 0x54, 0x20, 0x38, 0x51, 0x65
};

/* Expected GMAC tag for test_aes_gmac_ah256_1kBuf (1KB zero AAD) */
static const uint8_t gExpectedGmacAh256_1kTag[APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH] =
{
    0x2c, 0x37, 0xdf, 0xc8, 0x9a, 0xf1, 0x68, 0xf1,
    0x49, 0x08, 0xf5, 0x2f, 0x95, 0x84, 0x55, 0x23
};

/* Expected GMAC tag for test_aes_gmac_ah256_512bBuf (512B zero AAD) */
static const uint8_t gExpectedGmacAh256_512bTag[APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH] =
{
    0x47, 0xe4, 0xf6, 0x79, 0x55, 0x85, 0xb5, 0x66,
    0xd7, 0x76, 0x51, 0x12, 0x4f, 0x5a, 0x57, 0x00
};

/* input buffer for the GMAC AH AAD sweep (DMA source) */
uint8_t     gCryptoAesGmacAhInputBuf[TEST_CRYPTO_AES_HW_TEST_32K_BUF_LEN] __attribute__((aligned(SA2UL_CACHELINE_ALIGNMENT), section(".bss.filebuf")));
/* GMAC AH output buf (DMA destination, unused result) */
uint8_t     gCryptoAesGmacAhOutputBuf[TEST_CRYPTO_AES_HW_TEST_32K_BUF_LEN] __attribute__((aligned(SA2UL_CACHELINE_ALIGNMENT), section(".bss.filebuf")));

/* GHASH generated */
static uint8_t     gHash[SA2UL_GHASH_LENGTH_BYTES] __attribute__ ((aligned (SA2UL_CACHELINE_ALIGNMENT)));
/* GMAC AH Authentication tag buffer */
static uint8_t     gCryptoAesGmacAhTagBuf[APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH] __attribute__ ((aligned (SA2UL_CACHELINE_ALIGNMENT)));

/* Context memory */
static Crypto_Context gCryptoAesGmacAhContext __attribute__ ((aligned (SA2UL_CACHELINE_ALIGNMENT)));

/* Context Object */
SA2UL_ContextObject  gSa2ulCtxObj __attribute__ ((aligned (SA2UL_CACHELINE_ALIGNMENT)));

typedef struct
{
    uint16_t key;
    char operation[24];
    uint16_t dataSize;
    double performance;
}App_benchmark;

/* Local test functions */
static void test_aes_gmac_ah128_32kBuf(void *args);
static void test_aes_gmac_ah128_16kBuf(void *args);
static void test_aes_gmac_ah128_8kBuf(void *args);
static void test_aes_gmac_ah128_4kBuf(void *args);
static void test_aes_gmac_ah128_2kBuf(void *args);
static void test_aes_gmac_ah128_1kBuf(void *args);
static void test_aes_gmac_ah128_512bBuf(void *args);

static void test_aes_gmac_ah256_32kBuf(void *args);
static void test_aes_gmac_ah256_16kBuf(void *args);
static void test_aes_gmac_ah256_8kBuf(void *args);
static void test_aes_gmac_ah256_4kBuf(void *args);
static void test_aes_gmac_ah256_2kBuf(void *args);
static void test_aes_gmac_ah256_1kBuf(void *args);
static void test_aes_gmac_ah256_512bBuf(void *args);

void App_fillPerformanceResults(uint32_t t1, uint32_t t2, uint32_t numBytes, uint32_t key, uint32_t operation);
static const char *bytesToString(uint64_t bytes);
void App_printPerformanceLogs(void);

uint16_t gCount = 0;
App_benchmark results[TEST_CRYPTO_AES_TEST_CASES_COUNT];

void test_main(void *args)
{
    /* Open drivers to open the UART driver for console */
    Drivers_open();
    Board_driversOpen();
    UNITY_BEGIN();
    int32_t             status;
    Crypto_Handle    aesHandle;

    aesHandle = Crypto_open(&gCryptoAesGmacAhContext);
    DebugP_assert(aesHandle != NULL);

    DebugP_log("[CRYPTO] AES GMAC-AH-128 Hw tests started ...\r\n");
    RUN_TEST(test_aes_gmac_ah128_32kBuf,  20011, NULL);
    RUN_TEST(test_aes_gmac_ah128_16kBuf,  20012, NULL);
    RUN_TEST(test_aes_gmac_ah128_8kBuf,   20013, NULL);
    RUN_TEST(test_aes_gmac_ah128_4kBuf,   20014, NULL);
    RUN_TEST(test_aes_gmac_ah128_2kBuf,   20015, NULL);
    RUN_TEST(test_aes_gmac_ah128_1kBuf,   20016, NULL);
    RUN_TEST(test_aes_gmac_ah128_512bBuf, 20017, NULL);

    DebugP_log("[CRYPTO] AES GMAC-AH-256 Hw tests started ...\r\n");
    RUN_TEST(test_aes_gmac_ah256_32kBuf,  20021, NULL);
    RUN_TEST(test_aes_gmac_ah256_16kBuf,  20022, NULL);
    RUN_TEST(test_aes_gmac_ah256_8kBuf,   20023, NULL);
    RUN_TEST(test_aes_gmac_ah256_4kBuf,   20024, NULL);
    RUN_TEST(test_aes_gmac_ah256_2kBuf,   20025, NULL);
    RUN_TEST(test_aes_gmac_ah256_1kBuf,   20026, NULL);
    RUN_TEST(test_aes_gmac_ah256_512bBuf, 20027, NULL);

    App_printPerformanceLogs();
    /* Close AES instance */
    status = Crypto_close(aesHandle);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    UNITY_END();
    Board_driversClose();
    Drivers_close();
}

/** Unity framework required functions */
void setUp(void)
{
}

void tearDown(void)
{
}


void test_aes_gmac_ah128_32kBuf(void *args)
{
    int32_t             status;
    SA2UL_ContextParams ctxParams;
    uint32_t            t1, t2;

    /* Configure secure context for generating GHASH */
    memset(&ctxParams, 0, sizeof(ctxParams));
    ctxParams.opType       = SA2UL_OP_ENC;
    ctxParams.encAlg       = SA2UL_ENC_ALG_AES;
    ctxParams.encMode      = SA2UL_ENC_MODE_ECB;
    ctxParams.encKeySize   = SA2UL_ENC_KEYSIZE_128;
    ctxParams.encDirection = SA2UL_ENC_DIR_ENCRYPT;
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh128Key[0], APP_CRYPTO_AES_GMAC_AH_128_MAXKEY_LENGTH);
    ctxParams.inputLen = sizeof(gZeroArray);
    gSa2ulCtxObj.totalLengthInBytes = sizeof(gZeroArray);

    (void) memset(gCryptoAesGmacAhInputBuf, 0x00, TEST_CRYPTO_AES_HW_TEST_32K_BUF_LEN);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);
    CacheP_inv(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gZeroArray[0], sizeof(gZeroArray), gHash);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_32K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_128, APP_OPERATION_GHASH);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Configure secure context for AES GMAC AH generation */
    ctxParams.encMode      = SA2UL_ENC_MODE_GMAC_AH;
    ctxParams.aadLen       = TEST_CRYPTO_AES_HW_TEST_32K_BUF_LEN;
    /* Use the gHash generated by the ECB encryption for AES GMAC AH generation */
    (void) memcpy(ctxParams.ghash, (uint8_t*)gHash, SA2UL_GHASH_LENGTH_BYTES);
    (void) memcpy(ctxParams.iv, gCryptoAesGmacAhIv, APP_CRYPTO_AES_GMAC_AH_MAXIV_LENGTH);
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh128Key[0], APP_CRYPTO_AES_GMAC_AH_128_MAXKEY_LENGTH);
    ctxParams.inputLen = TEST_CRYPTO_AES_HW_TEST_32K_BUF_LEN;
    gSa2ulCtxObj.totalLengthInBytes = TEST_CRYPTO_AES_HW_TEST_32K_BUF_LEN;

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_32K_BUF_LEN, CacheP_TYPE_ALLD);
    CacheP_inv(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_32K_BUF_LEN, CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gCryptoAesGmacAhInputBuf[0], TEST_CRYPTO_AES_HW_TEST_32K_BUF_LEN, gCryptoAesGmacAhOutputBuf);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_32K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_128, APP_OPERATION_GMAC_AH_GEN);

    /* Copy computed authentication tag result to authentication tag buffer */
    (void) memcpy(gCryptoAesGmacAhTagBuf, gSa2ulCtxObj.computedHash, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);

    /* Compare computed tag against hardcoded expected tag for 32KB test */
    status = memcmp(gSa2ulCtxObj.computedHash, gExpectedGmacAh128_32kTag, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);
}

void test_aes_gmac_ah128_16kBuf(void *args)
{
    int32_t             status;
    SA2UL_ContextParams ctxParams;
    uint32_t            t1, t2;

    memset(&ctxParams, 0, sizeof(ctxParams));
    ctxParams.opType       = SA2UL_OP_ENC;
    ctxParams.encAlg       = SA2UL_ENC_ALG_AES;
    ctxParams.encMode      = SA2UL_ENC_MODE_ECB;
    ctxParams.encKeySize   = SA2UL_ENC_KEYSIZE_128;
    ctxParams.encDirection = SA2UL_ENC_DIR_ENCRYPT;
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh128Key[0], APP_CRYPTO_AES_GMAC_AH_128_MAXKEY_LENGTH);
    ctxParams.inputLen = sizeof(gZeroArray);
    gSa2ulCtxObj.totalLengthInBytes = sizeof(gZeroArray);

    (void) memset(gCryptoAesGmacAhInputBuf, 0x00, TEST_CRYPTO_AES_HW_TEST_16K_BUF_LEN);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);
    CacheP_inv(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gZeroArray[0], sizeof(gZeroArray), gHash);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_16K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_128, APP_OPERATION_GHASH);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Configure secure context for AES GMAC AH generation */
    ctxParams.encMode      = SA2UL_ENC_MODE_GMAC_AH;
    ctxParams.aadLen       = TEST_CRYPTO_AES_HW_TEST_16K_BUF_LEN;
    /* Use the gHash generated by the ECB encryption for AES GMAC AH generation */
    (void) memcpy(ctxParams.ghash, (uint8_t*)gHash, SA2UL_GHASH_LENGTH_BYTES);
    (void) memcpy(ctxParams.iv, gCryptoAesGmacAhIv, APP_CRYPTO_AES_GMAC_AH_MAXIV_LENGTH);
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh128Key[0], APP_CRYPTO_AES_GMAC_AH_128_MAXKEY_LENGTH);
    ctxParams.inputLen = TEST_CRYPTO_AES_HW_TEST_16K_BUF_LEN;
    gSa2ulCtxObj.totalLengthInBytes = TEST_CRYPTO_AES_HW_TEST_16K_BUF_LEN;

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_16K_BUF_LEN, CacheP_TYPE_ALLD);
    CacheP_inv(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_16K_BUF_LEN, CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gCryptoAesGmacAhInputBuf[0], TEST_CRYPTO_AES_HW_TEST_16K_BUF_LEN, gCryptoAesGmacAhOutputBuf);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_16K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_128, APP_OPERATION_GMAC_AH_GEN);

    /* Copy computed authentication tag result to authentication tag buffer */
    (void) memcpy(gCryptoAesGmacAhTagBuf, gSa2ulCtxObj.computedHash, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);

    /* Compare computed tag against hardcoded expected tag for 16KB test */
    status = memcmp(gSa2ulCtxObj.computedHash, gExpectedGmacAh128_16kTag, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);
}

void test_aes_gmac_ah128_8kBuf(void *args)
{
    int32_t             status;
    SA2UL_ContextParams ctxParams;
    uint32_t            t1, t2;

    memset(&ctxParams, 0, sizeof(ctxParams));
    ctxParams.opType       = SA2UL_OP_ENC;
    ctxParams.encAlg       = SA2UL_ENC_ALG_AES;
    ctxParams.encMode      = SA2UL_ENC_MODE_ECB;
    ctxParams.encKeySize   = SA2UL_ENC_KEYSIZE_128;
    ctxParams.encDirection = SA2UL_ENC_DIR_ENCRYPT;
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh128Key[0], APP_CRYPTO_AES_GMAC_AH_128_MAXKEY_LENGTH);
    ctxParams.inputLen = sizeof(gZeroArray);
    gSa2ulCtxObj.totalLengthInBytes = sizeof(gZeroArray);

    (void) memset(gCryptoAesGmacAhInputBuf, 0x00, TEST_CRYPTO_AES_HW_TEST_8K_BUF_LEN);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);
    CacheP_inv(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gZeroArray[0], sizeof(gZeroArray), gHash);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_8K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_128, APP_OPERATION_GHASH);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Configure secure context for AES GMAC AH generation */
    ctxParams.encMode      = SA2UL_ENC_MODE_GMAC_AH;
    ctxParams.aadLen       = TEST_CRYPTO_AES_HW_TEST_8K_BUF_LEN;
    /* Use the gHash generated by the ECB encryption for AES GMAC AH generation */
    (void) memcpy(ctxParams.ghash, (uint8_t*)gHash, SA2UL_GHASH_LENGTH_BYTES);
    (void) memcpy(ctxParams.iv, gCryptoAesGmacAhIv, APP_CRYPTO_AES_GMAC_AH_MAXIV_LENGTH);
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh128Key[0], APP_CRYPTO_AES_GMAC_AH_128_MAXKEY_LENGTH);
    ctxParams.inputLen = TEST_CRYPTO_AES_HW_TEST_8K_BUF_LEN;
    gSa2ulCtxObj.totalLengthInBytes = TEST_CRYPTO_AES_HW_TEST_8K_BUF_LEN;

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_8K_BUF_LEN, CacheP_TYPE_ALLD);
    CacheP_inv(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_8K_BUF_LEN, CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gCryptoAesGmacAhInputBuf[0], TEST_CRYPTO_AES_HW_TEST_8K_BUF_LEN, gCryptoAesGmacAhOutputBuf);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_8K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_128, APP_OPERATION_GMAC_AH_GEN);

    /* Copy computed authentication tag result to authentication tag buffer */
    (void) memcpy(gCryptoAesGmacAhTagBuf, gSa2ulCtxObj.computedHash, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);

    /* Compare computed tag against hardcoded expected tag for 8KB test */
    status = memcmp(gSa2ulCtxObj.computedHash, gExpectedGmacAh128_8kTag, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);
}

void test_aes_gmac_ah128_4kBuf(void *args)
{
    int32_t             status;
    SA2UL_ContextParams ctxParams;
    uint32_t            t1, t2;

    memset(&ctxParams, 0, sizeof(ctxParams));
    ctxParams.opType       = SA2UL_OP_ENC;
    ctxParams.encAlg       = SA2UL_ENC_ALG_AES;
    ctxParams.encMode      = SA2UL_ENC_MODE_ECB;
    ctxParams.encKeySize   = SA2UL_ENC_KEYSIZE_128;
    ctxParams.encDirection = SA2UL_ENC_DIR_ENCRYPT;
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh128Key[0], APP_CRYPTO_AES_GMAC_AH_128_MAXKEY_LENGTH);
    ctxParams.inputLen = sizeof(gZeroArray);
    gSa2ulCtxObj.totalLengthInBytes = sizeof(gZeroArray);

    (void) memset(gCryptoAesGmacAhInputBuf, 0x00, TEST_CRYPTO_AES_HW_TEST_4K_BUF_LEN);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);
    CacheP_inv(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gZeroArray[0], sizeof(gZeroArray), gHash);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_4K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_128, APP_OPERATION_GHASH);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Configure secure context for AES GMAC AH generation */
    ctxParams.encMode      = SA2UL_ENC_MODE_GMAC_AH;
    ctxParams.aadLen       = TEST_CRYPTO_AES_HW_TEST_4K_BUF_LEN;
    /* Use the gHash generated by the ECB encryption for AES GMAC AH generation */
    (void) memcpy(ctxParams.ghash, (uint8_t*)gHash, SA2UL_GHASH_LENGTH_BYTES);
    (void) memcpy(ctxParams.iv, gCryptoAesGmacAhIv, APP_CRYPTO_AES_GMAC_AH_MAXIV_LENGTH);
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh128Key[0], APP_CRYPTO_AES_GMAC_AH_128_MAXKEY_LENGTH);
    ctxParams.inputLen = TEST_CRYPTO_AES_HW_TEST_4K_BUF_LEN;
    gSa2ulCtxObj.totalLengthInBytes = TEST_CRYPTO_AES_HW_TEST_4K_BUF_LEN;

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_4K_BUF_LEN, CacheP_TYPE_ALLD);
    CacheP_inv(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_4K_BUF_LEN, CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gCryptoAesGmacAhInputBuf[0], TEST_CRYPTO_AES_HW_TEST_4K_BUF_LEN, gCryptoAesGmacAhOutputBuf);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_4K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_128, APP_OPERATION_GMAC_AH_GEN);

    /* Copy computed authentication tag result to authentication tag buffer */
    (void) memcpy(gCryptoAesGmacAhTagBuf, gSa2ulCtxObj.computedHash, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);

    /* Compare computed tag against hardcoded expected tag for 4KB test */
    status = memcmp(gSa2ulCtxObj.computedHash, gExpectedGmacAh128_4kTag, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);
}

void test_aes_gmac_ah128_2kBuf(void *args)
{
    int32_t             status;
    SA2UL_ContextParams ctxParams;
    uint32_t            t1, t2;

    memset(&ctxParams, 0, sizeof(ctxParams));
    ctxParams.opType       = SA2UL_OP_ENC;
    ctxParams.encAlg       = SA2UL_ENC_ALG_AES;
    ctxParams.encMode      = SA2UL_ENC_MODE_ECB;
    ctxParams.encKeySize   = SA2UL_ENC_KEYSIZE_128;
    ctxParams.encDirection = SA2UL_ENC_DIR_ENCRYPT;
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh128Key[0], APP_CRYPTO_AES_GMAC_AH_128_MAXKEY_LENGTH);
    ctxParams.inputLen = sizeof(gZeroArray);
    gSa2ulCtxObj.totalLengthInBytes = sizeof(gZeroArray);

    (void) memset(gCryptoAesGmacAhInputBuf, 0x00, TEST_CRYPTO_AES_HW_TEST_2K_BUF_LEN);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);
    CacheP_inv(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gZeroArray[0], sizeof(gZeroArray), gHash);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_2K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_128, APP_OPERATION_GHASH);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Configure secure context for AES GMAC AH generation */
    ctxParams.encMode      = SA2UL_ENC_MODE_GMAC_AH;
    ctxParams.aadLen       = TEST_CRYPTO_AES_HW_TEST_2K_BUF_LEN;
    /* Use the gHash generated by the ECB encryption for AES GMAC AH generation */
    (void) memcpy(ctxParams.ghash, (uint8_t*)gHash, SA2UL_GHASH_LENGTH_BYTES);
    (void) memcpy(ctxParams.iv, gCryptoAesGmacAhIv, APP_CRYPTO_AES_GMAC_AH_MAXIV_LENGTH);
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh128Key[0], APP_CRYPTO_AES_GMAC_AH_128_MAXKEY_LENGTH);
    ctxParams.inputLen = TEST_CRYPTO_AES_HW_TEST_2K_BUF_LEN;
    gSa2ulCtxObj.totalLengthInBytes = TEST_CRYPTO_AES_HW_TEST_2K_BUF_LEN;

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_2K_BUF_LEN, CacheP_TYPE_ALLD);
    CacheP_inv(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_2K_BUF_LEN, CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gCryptoAesGmacAhInputBuf[0], TEST_CRYPTO_AES_HW_TEST_2K_BUF_LEN, gCryptoAesGmacAhOutputBuf);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_2K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_128, APP_OPERATION_GMAC_AH_GEN);

    /* Copy computed authentication tag result to authentication tag buffer */
    (void) memcpy(gCryptoAesGmacAhTagBuf, gSa2ulCtxObj.computedHash, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);

    /* Compare computed tag against hardcoded expected tag for 2KB test */
    status = memcmp(gSa2ulCtxObj.computedHash, gExpectedGmacAh128_2kTag, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);
}

void test_aes_gmac_ah128_1kBuf(void *args)
{
    int32_t             status;
    SA2UL_ContextParams ctxParams;
    uint32_t            t1, t2;

    memset(&ctxParams, 0, sizeof(ctxParams));
    ctxParams.opType       = SA2UL_OP_ENC;
    ctxParams.encAlg       = SA2UL_ENC_ALG_AES;
    ctxParams.encMode      = SA2UL_ENC_MODE_ECB;
    ctxParams.encKeySize   = SA2UL_ENC_KEYSIZE_128;
    ctxParams.encDirection = SA2UL_ENC_DIR_ENCRYPT;
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh128Key[0], APP_CRYPTO_AES_GMAC_AH_128_MAXKEY_LENGTH);
    ctxParams.inputLen = sizeof(gZeroArray);
    gSa2ulCtxObj.totalLengthInBytes = sizeof(gZeroArray);

    (void) memset(gCryptoAesGmacAhInputBuf, 0x00, TEST_CRYPTO_AES_HW_TEST_1K_BUF_LEN);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);
    CacheP_inv(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gZeroArray[0], sizeof(gZeroArray), gHash);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_1K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_128, APP_OPERATION_GHASH);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Configure secure context for AES GMAC AH generation */
    ctxParams.encMode      = SA2UL_ENC_MODE_GMAC_AH;
    ctxParams.aadLen       = TEST_CRYPTO_AES_HW_TEST_1K_BUF_LEN;
    /* Use the gHash generated by the ECB encryption for AES GMAC AH generation */
    (void) memcpy(ctxParams.ghash, (uint8_t*)gHash, SA2UL_GHASH_LENGTH_BYTES);
    (void) memcpy(ctxParams.iv, gCryptoAesGmacAhIv, APP_CRYPTO_AES_GMAC_AH_MAXIV_LENGTH);
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh128Key[0], APP_CRYPTO_AES_GMAC_AH_128_MAXKEY_LENGTH);
    ctxParams.inputLen = TEST_CRYPTO_AES_HW_TEST_1K_BUF_LEN;
    gSa2ulCtxObj.totalLengthInBytes = TEST_CRYPTO_AES_HW_TEST_1K_BUF_LEN;

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_1K_BUF_LEN, CacheP_TYPE_ALLD);
    CacheP_inv(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_1K_BUF_LEN, CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gCryptoAesGmacAhInputBuf[0], TEST_CRYPTO_AES_HW_TEST_1K_BUF_LEN, gCryptoAesGmacAhOutputBuf);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_1K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_128, APP_OPERATION_GMAC_AH_GEN);

    /* Copy computed authentication tag result to authentication tag buffer */
    (void) memcpy(gCryptoAesGmacAhTagBuf, gSa2ulCtxObj.computedHash, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);

    /* Compare computed tag against hardcoded expected tag for 1KB test */
    status = memcmp(gSa2ulCtxObj.computedHash, gExpectedGmacAh128_1kTag, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);
}

void test_aes_gmac_ah128_512bBuf(void *args)
{
    int32_t             status;
    SA2UL_ContextParams ctxParams;
    uint32_t            t1, t2;

    memset(&ctxParams, 0, sizeof(ctxParams));
    ctxParams.opType       = SA2UL_OP_ENC;
    ctxParams.encAlg       = SA2UL_ENC_ALG_AES;
    ctxParams.encMode      = SA2UL_ENC_MODE_ECB;
    ctxParams.encKeySize   = SA2UL_ENC_KEYSIZE_128;
    ctxParams.encDirection = SA2UL_ENC_DIR_ENCRYPT;
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh128Key[0], APP_CRYPTO_AES_GMAC_AH_128_MAXKEY_LENGTH);
    ctxParams.inputLen = sizeof(gZeroArray);
    gSa2ulCtxObj.totalLengthInBytes = sizeof(gZeroArray);

    (void) memset(gCryptoAesGmacAhInputBuf, 0x00, TEST_CRYPTO_AES_HW_TEST_512B_BUF_LEN);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);
    CacheP_inv(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gZeroArray[0], sizeof(gZeroArray), gHash);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_512B_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_128, APP_OPERATION_GHASH);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Configure secure context for AES GMAC AH generation */
    ctxParams.encMode      = SA2UL_ENC_MODE_GMAC_AH;
    ctxParams.aadLen       = TEST_CRYPTO_AES_HW_TEST_512B_BUF_LEN;
    /* Use the gHash generated by the ECB encryption for AES GMAC AH generation */
    (void) memcpy(ctxParams.ghash, (uint8_t*)gHash, SA2UL_GHASH_LENGTH_BYTES);
    (void) memcpy(ctxParams.iv, gCryptoAesGmacAhIv, APP_CRYPTO_AES_GMAC_AH_MAXIV_LENGTH);
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh128Key[0], APP_CRYPTO_AES_GMAC_AH_128_MAXKEY_LENGTH);
    ctxParams.inputLen = TEST_CRYPTO_AES_HW_TEST_512B_BUF_LEN;
    gSa2ulCtxObj.totalLengthInBytes = TEST_CRYPTO_AES_HW_TEST_512B_BUF_LEN;

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_512B_BUF_LEN, CacheP_TYPE_ALLD);
    CacheP_inv(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_512B_BUF_LEN, CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gCryptoAesGmacAhInputBuf[0], TEST_CRYPTO_AES_HW_TEST_512B_BUF_LEN, gCryptoAesGmacAhOutputBuf);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_512B_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_128, APP_OPERATION_GMAC_AH_GEN);

    /* Copy computed authentication tag result to authentication tag buffer */
    (void) memcpy(gCryptoAesGmacAhTagBuf, gSa2ulCtxObj.computedHash, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);

    /* Compare computed tag against hardcoded expected tag for 512B test */
    status = memcmp(gSa2ulCtxObj.computedHash, gExpectedGmacAh128_512bTag, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);
}

void test_aes_gmac_ah256_32kBuf(void *args)
{
    int32_t             status;
    SA2UL_ContextParams ctxParams;
    uint32_t            t1, t2;

    memset(&ctxParams, 0, sizeof(ctxParams));
    ctxParams.opType       = SA2UL_OP_ENC;
    ctxParams.encAlg       = SA2UL_ENC_ALG_AES;
    ctxParams.encMode      = SA2UL_ENC_MODE_ECB;
    ctxParams.encKeySize   = SA2UL_ENC_KEYSIZE_256;
    ctxParams.encDirection = SA2UL_ENC_DIR_ENCRYPT;
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh256Key[0], APP_CRYPTO_AES_GMAC_AH_256_MAX_KEY_LENGTH);
    ctxParams.inputLen = sizeof(gZeroArray);
    gSa2ulCtxObj.totalLengthInBytes = sizeof(gZeroArray);

    (void) memset(gCryptoAesGmacAhInputBuf, 0x00, TEST_CRYPTO_AES_HW_TEST_32K_BUF_LEN);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);
    CacheP_inv(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gZeroArray[0], sizeof(gZeroArray), gHash);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_32K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_256, APP_OPERATION_GHASH);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Configure secure context for AES GMAC AH generation */
    ctxParams.encMode      = SA2UL_ENC_MODE_GMAC_AH;
    ctxParams.aadLen       = TEST_CRYPTO_AES_HW_TEST_32K_BUF_LEN;
    /* Use the gHash generated by the ECB encryption for AES GMAC AH generation */
    (void) memcpy(ctxParams.ghash, (uint8_t*)gHash, SA2UL_GHASH_LENGTH_BYTES);
    (void) memcpy(ctxParams.iv, gCryptoAesGmacAhIv, APP_CRYPTO_AES_GMAC_AH_MAXIV_LENGTH);
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh256Key[0], APP_CRYPTO_AES_GMAC_AH_256_MAX_KEY_LENGTH);
    ctxParams.inputLen = TEST_CRYPTO_AES_HW_TEST_32K_BUF_LEN;
    gSa2ulCtxObj.totalLengthInBytes = TEST_CRYPTO_AES_HW_TEST_32K_BUF_LEN;

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_32K_BUF_LEN, CacheP_TYPE_ALLD);
    CacheP_inv(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_32K_BUF_LEN, CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gCryptoAesGmacAhInputBuf[0], TEST_CRYPTO_AES_HW_TEST_32K_BUF_LEN, gCryptoAesGmacAhOutputBuf);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_32K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_256, APP_OPERATION_GMAC_AH_GEN);

    /* Copy computed authentication tag result to authentication tag buffer */
    (void) memcpy(gCryptoAesGmacAhTagBuf, gSa2ulCtxObj.computedHash, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);

    /* Compare computed tag against hardcoded expected tag for 32KB test */
    status = memcmp(gSa2ulCtxObj.computedHash, gExpectedGmacAh256_32kTag, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);
}

void test_aes_gmac_ah256_16kBuf(void *args)
{
    int32_t             status;
    SA2UL_ContextParams ctxParams;
    uint32_t            t1, t2;

    memset(&ctxParams, 0, sizeof(ctxParams));
    ctxParams.opType       = SA2UL_OP_ENC;
    ctxParams.encAlg       = SA2UL_ENC_ALG_AES;
    ctxParams.encMode      = SA2UL_ENC_MODE_ECB;
    ctxParams.encKeySize   = SA2UL_ENC_KEYSIZE_256;
    ctxParams.encDirection = SA2UL_ENC_DIR_ENCRYPT;
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh256Key[0], APP_CRYPTO_AES_GMAC_AH_256_MAX_KEY_LENGTH);
    ctxParams.inputLen = sizeof(gZeroArray);
    gSa2ulCtxObj.totalLengthInBytes = sizeof(gZeroArray);

    (void) memset(gCryptoAesGmacAhInputBuf, 0x00, TEST_CRYPTO_AES_HW_TEST_16K_BUF_LEN);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);
    CacheP_inv(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gZeroArray[0], sizeof(gZeroArray), gHash);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_16K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_256, APP_OPERATION_GHASH);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Configure secure context for AES GMAC AH generation */
    ctxParams.encMode      = SA2UL_ENC_MODE_GMAC_AH;
    ctxParams.aadLen       = TEST_CRYPTO_AES_HW_TEST_16K_BUF_LEN;
    /* Use the gHash generated by the ECB encryption for AES GMAC AH generation */
    (void) memcpy(ctxParams.ghash, (uint8_t*)gHash, SA2UL_GHASH_LENGTH_BYTES);
    (void) memcpy(ctxParams.iv, gCryptoAesGmacAhIv, APP_CRYPTO_AES_GMAC_AH_MAXIV_LENGTH);
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh256Key[0], APP_CRYPTO_AES_GMAC_AH_256_MAX_KEY_LENGTH);
    ctxParams.inputLen = TEST_CRYPTO_AES_HW_TEST_16K_BUF_LEN;
    gSa2ulCtxObj.totalLengthInBytes = TEST_CRYPTO_AES_HW_TEST_16K_BUF_LEN;

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_16K_BUF_LEN, CacheP_TYPE_ALLD);
    CacheP_inv(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_16K_BUF_LEN, CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gCryptoAesGmacAhInputBuf[0], TEST_CRYPTO_AES_HW_TEST_16K_BUF_LEN, gCryptoAesGmacAhOutputBuf);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_16K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_256, APP_OPERATION_GMAC_AH_GEN);

    /* Copy computed authentication tag result to authentication tag buffer */
    (void) memcpy(gCryptoAesGmacAhTagBuf, gSa2ulCtxObj.computedHash, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);

    /* Compare computed tag against hardcoded expected tag for 16KB test */
    status = memcmp(gSa2ulCtxObj.computedHash, gExpectedGmacAh256_16kTag, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);
}

void test_aes_gmac_ah256_8kBuf(void *args)
{
    int32_t             status;
    SA2UL_ContextParams ctxParams;
    uint32_t            t1, t2;

    memset(&ctxParams, 0, sizeof(ctxParams));
    ctxParams.opType       = SA2UL_OP_ENC;
    ctxParams.encAlg       = SA2UL_ENC_ALG_AES;
    ctxParams.encMode      = SA2UL_ENC_MODE_ECB;
    ctxParams.encKeySize   = SA2UL_ENC_KEYSIZE_256;
    ctxParams.encDirection = SA2UL_ENC_DIR_ENCRYPT;
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh256Key[0], APP_CRYPTO_AES_GMAC_AH_256_MAX_KEY_LENGTH);
    ctxParams.inputLen = sizeof(gZeroArray);
    gSa2ulCtxObj.totalLengthInBytes = sizeof(gZeroArray);

    (void) memset(gCryptoAesGmacAhInputBuf, 0x00, TEST_CRYPTO_AES_HW_TEST_8K_BUF_LEN);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);
    CacheP_inv(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gZeroArray[0], sizeof(gZeroArray), gHash);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_8K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_256, APP_OPERATION_GHASH);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Configure secure context for AES GMAC AH generation */
    ctxParams.encMode      = SA2UL_ENC_MODE_GMAC_AH;
    ctxParams.aadLen       = TEST_CRYPTO_AES_HW_TEST_8K_BUF_LEN;
    /* Use the gHash generated by the ECB encryption for AES GMAC AH generation */
    (void) memcpy(ctxParams.ghash, (uint8_t*)gHash, SA2UL_GHASH_LENGTH_BYTES);
    (void) memcpy(ctxParams.iv, gCryptoAesGmacAhIv, APP_CRYPTO_AES_GMAC_AH_MAXIV_LENGTH);
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh256Key[0], APP_CRYPTO_AES_GMAC_AH_256_MAX_KEY_LENGTH);
    ctxParams.inputLen = TEST_CRYPTO_AES_HW_TEST_8K_BUF_LEN;
    gSa2ulCtxObj.totalLengthInBytes = TEST_CRYPTO_AES_HW_TEST_8K_BUF_LEN;

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_8K_BUF_LEN, CacheP_TYPE_ALLD);
    CacheP_inv(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_8K_BUF_LEN, CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gCryptoAesGmacAhInputBuf[0], TEST_CRYPTO_AES_HW_TEST_8K_BUF_LEN, gCryptoAesGmacAhOutputBuf);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_8K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_256, APP_OPERATION_GMAC_AH_GEN);

    /* Copy computed authentication tag result to authentication tag buffer */
    (void) memcpy(gCryptoAesGmacAhTagBuf, gSa2ulCtxObj.computedHash, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);

    /* Compare computed tag against hardcoded expected tag for 8KB test */
    status = memcmp(gSa2ulCtxObj.computedHash, gExpectedGmacAh256_8kTag, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);
}

void test_aes_gmac_ah256_4kBuf(void *args)
{
    int32_t             status;
    SA2UL_ContextParams ctxParams;
    uint32_t            t1, t2;

    memset(&ctxParams, 0, sizeof(ctxParams));
    ctxParams.opType       = SA2UL_OP_ENC;
    ctxParams.encAlg       = SA2UL_ENC_ALG_AES;
    ctxParams.encMode      = SA2UL_ENC_MODE_ECB;
    ctxParams.encKeySize   = SA2UL_ENC_KEYSIZE_256;
    ctxParams.encDirection = SA2UL_ENC_DIR_ENCRYPT;
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh256Key[0], APP_CRYPTO_AES_GMAC_AH_256_MAX_KEY_LENGTH);
    ctxParams.inputLen = sizeof(gZeroArray);
    gSa2ulCtxObj.totalLengthInBytes = sizeof(gZeroArray);

    (void) memset(gCryptoAesGmacAhInputBuf, 0x00, TEST_CRYPTO_AES_HW_TEST_4K_BUF_LEN);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);
    CacheP_inv(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gZeroArray[0], sizeof(gZeroArray), gHash);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_4K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_256, APP_OPERATION_GHASH);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Configure secure context for AES GMAC AH generation */
    ctxParams.encMode      = SA2UL_ENC_MODE_GMAC_AH;
    ctxParams.aadLen       = TEST_CRYPTO_AES_HW_TEST_4K_BUF_LEN;
    /* Use the gHash generated by the ECB encryption for AES GMAC AH generation */
    (void) memcpy(ctxParams.ghash, (uint8_t*)gHash, SA2UL_GHASH_LENGTH_BYTES);
    (void) memcpy(ctxParams.iv, gCryptoAesGmacAhIv, APP_CRYPTO_AES_GMAC_AH_MAXIV_LENGTH);
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh256Key[0], APP_CRYPTO_AES_GMAC_AH_256_MAX_KEY_LENGTH);
    ctxParams.inputLen = TEST_CRYPTO_AES_HW_TEST_4K_BUF_LEN;
    gSa2ulCtxObj.totalLengthInBytes = TEST_CRYPTO_AES_HW_TEST_4K_BUF_LEN;

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_4K_BUF_LEN, CacheP_TYPE_ALLD);
    CacheP_inv(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_4K_BUF_LEN, CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gCryptoAesGmacAhInputBuf[0], TEST_CRYPTO_AES_HW_TEST_4K_BUF_LEN, gCryptoAesGmacAhOutputBuf);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_4K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_256, APP_OPERATION_GMAC_AH_GEN);

    /* Copy computed authentication tag result to authentication tag buffer */
    (void) memcpy(gCryptoAesGmacAhTagBuf, gSa2ulCtxObj.computedHash, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);

    /* Compare computed tag against hardcoded expected tag for 4KB test */
    status = memcmp(gSa2ulCtxObj.computedHash, gExpectedGmacAh256_4kTag, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);
}

void test_aes_gmac_ah256_2kBuf(void *args)
{
    int32_t             status;
    SA2UL_ContextParams ctxParams;
    uint32_t            t1, t2;

    memset(&ctxParams, 0, sizeof(ctxParams));
    ctxParams.opType       = SA2UL_OP_ENC;
    ctxParams.encAlg       = SA2UL_ENC_ALG_AES;
    ctxParams.encMode      = SA2UL_ENC_MODE_ECB;
    ctxParams.encKeySize   = SA2UL_ENC_KEYSIZE_256;
    ctxParams.encDirection = SA2UL_ENC_DIR_ENCRYPT;
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh256Key[0], APP_CRYPTO_AES_GMAC_AH_256_MAX_KEY_LENGTH);
    ctxParams.inputLen = sizeof(gZeroArray);
    gSa2ulCtxObj.totalLengthInBytes = sizeof(gZeroArray);

    (void) memset(gCryptoAesGmacAhInputBuf, 0x00, TEST_CRYPTO_AES_HW_TEST_2K_BUF_LEN);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);
    CacheP_inv(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gZeroArray[0], sizeof(gZeroArray), gHash);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_2K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_256, APP_OPERATION_GHASH);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Configure secure context for AES GMAC AH generation */
    ctxParams.encMode      = SA2UL_ENC_MODE_GMAC_AH;
    ctxParams.aadLen       = TEST_CRYPTO_AES_HW_TEST_2K_BUF_LEN;
    /* Use the gHash generated by the ECB encryption for AES GMAC AH generation */
    (void) memcpy(ctxParams.ghash, (uint8_t*)gHash, SA2UL_GHASH_LENGTH_BYTES);
    (void) memcpy(ctxParams.iv, gCryptoAesGmacAhIv, APP_CRYPTO_AES_GMAC_AH_MAXIV_LENGTH);
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh256Key[0], APP_CRYPTO_AES_GMAC_AH_256_MAX_KEY_LENGTH);
    ctxParams.inputLen = TEST_CRYPTO_AES_HW_TEST_2K_BUF_LEN;
    gSa2ulCtxObj.totalLengthInBytes = TEST_CRYPTO_AES_HW_TEST_2K_BUF_LEN;

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_2K_BUF_LEN, CacheP_TYPE_ALLD);
    CacheP_inv(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_2K_BUF_LEN, CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gCryptoAesGmacAhInputBuf[0], TEST_CRYPTO_AES_HW_TEST_2K_BUF_LEN, gCryptoAesGmacAhOutputBuf);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_2K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_256, APP_OPERATION_GMAC_AH_GEN);

    /* Copy computed authentication tag result to authentication tag buffer */
    (void) memcpy(gCryptoAesGmacAhTagBuf, gSa2ulCtxObj.computedHash, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);

    /* Compare computed tag against hardcoded expected tag for 2KB test */
    status = memcmp(gSa2ulCtxObj.computedHash, gExpectedGmacAh256_2kTag, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);
}

void test_aes_gmac_ah256_1kBuf(void *args)
{
    int32_t             status;
    SA2UL_ContextParams ctxParams;
    uint32_t            t1, t2;

    memset(&ctxParams, 0, sizeof(ctxParams));
    ctxParams.opType       = SA2UL_OP_ENC;
    ctxParams.encAlg       = SA2UL_ENC_ALG_AES;
    ctxParams.encMode      = SA2UL_ENC_MODE_ECB;
    ctxParams.encKeySize   = SA2UL_ENC_KEYSIZE_256;
    ctxParams.encDirection = SA2UL_ENC_DIR_ENCRYPT;
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh256Key[0], APP_CRYPTO_AES_GMAC_AH_256_MAX_KEY_LENGTH);
    ctxParams.inputLen = sizeof(gZeroArray);
    gSa2ulCtxObj.totalLengthInBytes = sizeof(gZeroArray);

    (void) memset(gCryptoAesGmacAhInputBuf, 0x00, TEST_CRYPTO_AES_HW_TEST_1K_BUF_LEN);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);
    CacheP_inv(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gZeroArray[0], sizeof(gZeroArray), gHash);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_1K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_256, APP_OPERATION_GHASH);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Configure secure context for AES GMAC AH generation */
    ctxParams.encMode      = SA2UL_ENC_MODE_GMAC_AH;
    ctxParams.aadLen       = TEST_CRYPTO_AES_HW_TEST_1K_BUF_LEN;
    /* Use the gHash generated by the ECB encryption for AES GMAC AH generation */
    (void) memcpy(ctxParams.ghash, (uint8_t*)gHash, SA2UL_GHASH_LENGTH_BYTES);
    (void) memcpy(ctxParams.iv, gCryptoAesGmacAhIv, APP_CRYPTO_AES_GMAC_AH_MAXIV_LENGTH);
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh256Key[0], APP_CRYPTO_AES_GMAC_AH_256_MAX_KEY_LENGTH);
    ctxParams.inputLen = TEST_CRYPTO_AES_HW_TEST_1K_BUF_LEN;
    gSa2ulCtxObj.totalLengthInBytes = TEST_CRYPTO_AES_HW_TEST_1K_BUF_LEN;

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_1K_BUF_LEN, CacheP_TYPE_ALLD);
    CacheP_inv(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_1K_BUF_LEN, CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gCryptoAesGmacAhInputBuf[0], TEST_CRYPTO_AES_HW_TEST_1K_BUF_LEN, gCryptoAesGmacAhOutputBuf);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_1K_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_256, APP_OPERATION_GMAC_AH_GEN);

    /* Copy computed authentication tag result to authentication tag buffer */
    (void) memcpy(gCryptoAesGmacAhTagBuf, gSa2ulCtxObj.computedHash, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);

    /* Compare computed tag against hardcoded expected tag for 1KB test */
    status = memcmp(gSa2ulCtxObj.computedHash, gExpectedGmacAh256_1kTag, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);
}

void test_aes_gmac_ah256_512bBuf(void *args)
{
    int32_t             status;
    SA2UL_ContextParams ctxParams;
    uint32_t            t1, t2;

    memset(&ctxParams, 0, sizeof(ctxParams));
    ctxParams.opType       = SA2UL_OP_ENC;
    ctxParams.encAlg       = SA2UL_ENC_ALG_AES;
    ctxParams.encMode      = SA2UL_ENC_MODE_ECB;
    ctxParams.encKeySize   = SA2UL_ENC_KEYSIZE_256;
    ctxParams.encDirection = SA2UL_ENC_DIR_ENCRYPT;
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh256Key[0], APP_CRYPTO_AES_GMAC_AH_256_MAX_KEY_LENGTH);
    ctxParams.inputLen = sizeof(gZeroArray);
    gSa2ulCtxObj.totalLengthInBytes = sizeof(gZeroArray);

    (void) memset(gCryptoAesGmacAhInputBuf, 0x00, TEST_CRYPTO_AES_HW_TEST_512B_BUF_LEN);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);
    CacheP_inv(gZeroArray, sizeof(gZeroArray), CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gZeroArray[0], sizeof(gZeroArray), gHash);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_512B_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_256, APP_OPERATION_GHASH);

    CycleCounterP_reset();
    t1 = CycleCounterP_getCount32();

    /* Configure secure context for AES GMAC AH generation */
    ctxParams.encMode      = SA2UL_ENC_MODE_GMAC_AH;
    ctxParams.aadLen       = TEST_CRYPTO_AES_HW_TEST_512B_BUF_LEN;
    /* Use the gHash generated by the ECB encryption for AES GMAC AH generation */
    (void) memcpy(ctxParams.ghash, (uint8_t*)gHash, SA2UL_GHASH_LENGTH_BYTES);
    (void) memcpy(ctxParams.iv, gCryptoAesGmacAhIv, APP_CRYPTO_AES_GMAC_AH_MAXIV_LENGTH);
    (void) memcpy(&ctxParams.key[0], &gCryptoAesGmacAh256Key[0], APP_CRYPTO_AES_GMAC_AH_256_MAX_KEY_LENGTH);
    ctxParams.inputLen = TEST_CRYPTO_AES_HW_TEST_512B_BUF_LEN;
    gSa2ulCtxObj.totalLengthInBytes = TEST_CRYPTO_AES_HW_TEST_512B_BUF_LEN;

    /* Function to configure secure context */
    status = SA2UL_contextAlloc(gCryptoAesGmacAhContext.drvHandle, &gSa2ulCtxObj, &ctxParams);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Perform cache writeback */
    CacheP_wb(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_512B_BUF_LEN, CacheP_TYPE_ALLD);
    CacheP_inv(gCryptoAesGmacAhInputBuf, TEST_CRYPTO_AES_HW_TEST_512B_BUF_LEN, CacheP_TYPE_ALLD);

    /* Encryption */
    /* Function to transfer and receive data buffer */
    status = SA2UL_contextProcess(&gSa2ulCtxObj, &gCryptoAesGmacAhInputBuf[0], TEST_CRYPTO_AES_HW_TEST_512B_BUF_LEN, gCryptoAesGmacAhOutputBuf);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    /* Function to free secure context configuration */
    status = SA2UL_contextFree(&gSa2ulCtxObj);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);

    t2 = CycleCounterP_getCount32();
    App_fillPerformanceResults(t1, t2, TEST_CRYPTO_AES_HW_TEST_512B_BUF_LEN, APP_CRYPTO_AES_GMAC_AH_256, APP_OPERATION_GMAC_AH_GEN);

    /* Copy computed authentication tag result to authentication tag buffer */
    (void) memcpy(gCryptoAesGmacAhTagBuf, gSa2ulCtxObj.computedHash, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);

    /* Compare computed tag against hardcoded expected tag for 512B test */
    status = memcmp(gSa2ulCtxObj.computedHash, gExpectedGmacAh256_512bTag, APP_CRYPTO_AES_GMAC_AH_AUTHTAG_LENGTH);
    TEST_ASSERT_EQUAL_UINT32(SystemP_SUCCESS, status);
}

static const char *bytesToString(uint64_t bytes)
{
	char *suffix[] = {"B", "KB", "MB", "GB", "TB"};
	char length = sizeof(suffix) / sizeof(suffix[0]);

	int i = 0;
	double dblBytes = bytes;

	if (bytes > 1024.0) {
        for (i = 0; ((bytes / 1024.0) > 0) && (i < (length-1)); i++, bytes /= 1024.0)
        {
			dblBytes = bytes / 1024.0;
        }
	}

	static char output[200];
	(void) sprintf(output, "%.02lf %s", dblBytes, suffix[i]);
	return output;
}

void App_fillPerformanceResults(uint32_t t1, uint32_t t2, uint32_t numBytes, uint32_t key, uint32_t operation)
{
    uint32_t diffCnt = 0;
    double cpuClkMHz = 0;
    double throughputInMBps = 0;
    cpuClkMHz = SOC_getSelfCpuClk()/1000000;
    diffCnt = (t2 - t1);
    throughputInMBps  = (double) numBytes * cpuClkMHz/(double) diffCnt;

    App_benchmark *table = &results[gCount];
    gCount++;
    table-> key = key;

    if(operation == APP_OPERATION_GHASH)
    {
        (void) strcpy(table->operation, "GHASH generation");
    }
    else
    {
        (void) strcpy(table->operation, "GMAC AH Generation");
    }
    table->dataSize = numBytes;
    table->performance = (double)(8.0 * throughputInMBps);
}


void App_printPerformanceLogs()
{
    double cpuClkMHz = SOC_getSelfCpuClk()/1000000;
    DebugP_log("BENCHMARK START - SA2UL - AES GMAC AH \r\n");
    DebugP_log("- Software/Application used : test_sa2ul_aes_gmac_ah \r\n");
    DebugP_log("- Code Placement            : OCMC \r\n");
    DebugP_log("- Data Placement            : OCMC \r\n");
    DebugP_log("- Input Data sizes          : 512B, 1KB, 2KB, 4KB, 8KB, 16KB and 32KB\r\n");
    DebugP_log("- CPU with operating speed  : R5F with %dMHZ \r\n", (uint32_t)cpuClkMHz);
    DebugP_log("| Key Length | operation  | Size | Performance (Mbps) | \r\n");
    DebugP_log("|-------------|------------|------|-------------| \r\n");
    for( uint32_t i = 0; i < TEST_CRYPTO_AES_TEST_CASES_COUNT; i++)
    {
        DebugP_log("| %d | %s | %s | %lf |\r\n", results[i].key,  \
                    results[i].operation, bytesToString(results[i].dataSize), results[i].performance);
    }
    DebugP_log("BENCHMARK END\r\n");
}