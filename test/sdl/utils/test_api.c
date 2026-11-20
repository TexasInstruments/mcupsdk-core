/* Copyright (c) 2023 Texas Instruments Incorporated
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
 *
 */

 /**
 *  \file     test_api.c
 *
 *  \brief    This file contains sdl_r5_utils.asm test code.
 *
 *  \details   API tests
 **/



#include "test_main.h"
#include "unity.h"
#include "unity_config.h"



#define SDL_MPU_REGION_MAX     4U

/*===========================================================================*/
/*                         Declarations                                      */
/*===========================================================================*/

/* Declaration of Global structure to contain all register values*/
SDL_R5FCPU_StaticRegs  r5fCpuStaticRegs;
SDL_R5MPU_staticRegs   r5fMpuStaticRegs;

int32_t  sdl_apiTest(void);
int32_t  sdl_apiNegTest(void);
void    print_CPU_RegisterValue(SDL_R5FCPU_StaticRegs  *r5fCpuStaticRegs);

/*===========================================================================*/
/*                         Local Function definitions                        */
/*===========================================================================*/
static int32_t SDL_UTILS_enable_event_bus_test()
{
    volatile uint32_t r5_before1 = 0;
    volatile uint32_t r5_after1 = 0;
    asm volatile ("mov %0, r5" : "=r" (r5_before1));
    SDL_UTILS_enable_event_bus();
    asm volatile ("mov %0, r5" : "=r" (r5_after1));

    return (r5_after1 == r5_before1) ? 0 : 1;  /* 0 = pass */
}
static int32_t SDL_UTILS_enable_cache_event_bus_test()
{
    volatile uint32_t r5_before2 = 0;
    volatile uint32_t r5_after2 = 0;
    asm volatile ("mov %0, r5" : "=r" (r5_before2));
    SDL_UTILS_enable_cache_event_bus();
    asm volatile ("mov %0, r5" : "=r" (r5_after2));

    return (r5_after2 == r5_before2) ? 0 : 1;  /* 0 = pass */
}
void  print_CPU_RegisterValue(SDL_R5FCPU_StaticRegs  *r5fCpuStaticRegs)
{
    DebugP_log("The SCTLR register value  is  0x%x \r\n",r5fCpuStaticRegs->SCTLR);
    DebugP_log("The ACTLR register value  is  0x%x \r\n",r5fCpuStaticRegs->ACTLR);
    DebugP_log("The SecondaryACTLR register value  is  0x%x \r\n",r5fCpuStaticRegs->SecondaryACTLR);
    DebugP_log("The CPACR register value  is  0x%x \r\n",r5fCpuStaticRegs->CPACR);
    DebugP_log("The BTCMRegionR register value  is  0x%x \r\n", r5fCpuStaticRegs->BTCMRegionR);
    DebugP_log("The ATCMRegionR register value  is  0x%x \r\n",r5fCpuStaticRegs->ATCMRegionR);
    DebugP_log("The SlavePortControlR register value  is  0x%x \r\n",r5fCpuStaticRegs->SlavePortControlR);
    DebugP_log("The CONTEXTIDR register value  is  0x%x \r\n",r5fCpuStaticRegs->CONTEXTIDR);
    DebugP_log("The nVALIRQSET register value  is  0x%x \r\n",r5fCpuStaticRegs->nVALIRQSET);
    DebugP_log("The nVALFIQSET register value  is  0x%x \r\n",r5fCpuStaticRegs->nVALFIQSET);
    DebugP_log("The nVALRESETSET register value  is  0x%x \r\n",r5fCpuStaticRegs->nVALRESETSET);
    DebugP_log("The nVALDEBUGSET register value  is  0x%x \r\n",r5fCpuStaticRegs->nVALDEBUGSET);
    DebugP_log("The nVALIRQCLEAR register value  is  0x%x \r\n",r5fCpuStaticRegs->nVALIRQCLEAR);
    DebugP_log("The nVALFIQCLEAR register value  is  0x%x \r\n",r5fCpuStaticRegs->nVALFIQCLEAR);
    DebugP_log("The nVALRESETCLEAR register value  is  0x%x \r\n",r5fCpuStaticRegs->nVALRESETCLEAR);
    DebugP_log("The nVALDEBUGCLEAR register value  is  0x%x \r\n",r5fCpuStaticRegs->nVALDEBUGCLEAR);
    DebugP_log("The BuildOption1R register value  is  0x%x \r\n",r5fCpuStaticRegs->BuildOption1R);
    DebugP_log("The BuildOption2R register value  is  0x%x \r\n",r5fCpuStaticRegs->BuildOption2R);
    DebugP_log("The PinOptionR register value  is  0x%x \r\n",r5fCpuStaticRegs->PinOptionR);
    DebugP_log("The LLPPnormalAXIRR register value  is  0x%x \r\n",r5fCpuStaticRegs->LLPPnormalAXIRR);
    DebugP_log("The LLPPvirtualAXIRR register value  is  0x%x \r\n",r5fCpuStaticRegs->LLPPvirtualAXIRR);
    DebugP_log("The AHBRR register value  is  0x%x \r\n",r5fCpuStaticRegs->AHBRR);
    DebugP_log("The PMCNTENSET register value  is  0x%x \r\n",r5fCpuStaticRegs->PMCNTENSET);
    DebugP_log("The PMCR register value  is  0x%x \r\n",r5fCpuStaticRegs->PMCR);
    DebugP_log("The PMUSERENR register value  is  0x%x \r\n",r5fCpuStaticRegs->PMUSERENR);
    DebugP_log("The PMINTENSET register value  is  0x%x \r\n",r5fCpuStaticRegs->PMINTENSET);
    DebugP_log("The PMINTENCLR register value  is  0x%x \r\n",r5fCpuStaticRegs->PMINTENCLR);
}
int32_t sdl_apiTest(void)
{
    int32_t testResult=0;
    uint32_t SDL_MPU_region;
    /*Read all R5F cpu static registers*/
    testResult = SDL_CPU_staticRegisterRead(&r5fCpuStaticRegs);

    for(SDL_MPU_region = 0; SDL_MPU_region < SDL_MPU_REGION_MAX; SDL_MPU_region++)
    {
        SDL_R5MPU_readStaticRegisters(&r5fMpuStaticRegs, SDL_MPU_region);
        DebugP_log("The MPU Register read started for MPU REGION -> 0x%d \r\n\n",SDL_MPU_region);

        DebugP_log("The SCTLR register value  is  0x%x \r\n",r5fMpuStaticRegs.sysControlReg);
        DebugP_log("The MPUIR register value  is  0x%x \r\n",r5fMpuStaticRegs.mpuTypeReg);
        DebugP_log("The RGNR register value  is  0x%x \r\n",r5fMpuStaticRegs.regionId);
        DebugP_log("The MPURbaseAddr register value  is  0x%x \r\n",r5fMpuStaticRegs.baseAddr);
        DebugP_log("The MPURsize register value  is  0x%x \r\n",r5fMpuStaticRegs.size);
        DebugP_log("The MPURaccessControl register value  is  0x%x \r\n\n",r5fMpuStaticRegs.accessPermission);
    }

    if (testResult==SDL_PASS)
    {
        DebugP_log("All the R5F MPU Static register read are complete. \r\n\n");
        testResult = SDL_PASS;
    }
    else
    {
        DebugP_log("Some MPU Register read are fail. \r\n\n");
        testResult = SDL_EBADARGS;
    }
    /*Print All register values*/
    print_CPU_RegisterValue(&r5fCpuStaticRegs);

	if(testResult == 0)
  	{
		testResult=SDL_UTILS_getCFLR();

		if (testResult != SDL_PASS)
		{
			DebugP_log("\n  SDL_UTILS_getCFLR API test failed on line no: %d\r\n", __LINE__);
			testResult = -1;
		}
	}
	if(testResult == 0)
  	{
		testResult=SDL_UTILS_getPMOVSR();

		if (testResult != SDL_PASS)
		{
			DebugP_log("\n  SDL_UTILS_getPMOVSR API test failed on line no: %d\r\n", __LINE__);
			testResult = -1;
		}
	}
	if(testResult == 0)
  	{
		testResult=SDL_UTILS_getDFSR();

		if (testResult != SDL_PASS)
		{
			DebugP_log("\n SDL_UTILS_getDFSR API test failed on line no: %d\r\n", __LINE__);
			testResult = -1;
		}
	}
	if(testResult == 0)
  	{
		testResult=SDL_UTILS_getDFAR();

		if (testResult != SDL_PASS)
		{
			DebugP_log("\n SDL_UTILS_getDFAR API test failed on line no: %d\r\n", __LINE__);
			testResult = -1;
		}
	}
	if(testResult == 0)
  	{
		testResult=SDL_UTILS_getIFSR();

		if (testResult != SDL_PASS)
		{
			DebugP_log("\n SDL_UTILS_getIFSR API test failed on line no: %d\r\n", __LINE__);
			testResult = -1;
		}
	}
	if(testResult == 0)
  	{
		testResult=SDL_UTILS_getIFAR();

		if (testResult != SDL_PASS)
		{
			DebugP_log("\n SDL_UTILS_getIFAR API test failed on line no: %d\r\n", __LINE__);
			testResult = -1;
		}
	}
    if(testResult == 0)
  	{
		testResult=SDL_UTILS_enable_event_bus_test();

		if (testResult != SDL_PASS)
		{
			DebugP_log("\n SDL_UTILS_enable_event_bus API test failed on line no: %d\r\n", __LINE__);
			testResult = -1;
		}
	}
    if(testResult == 0)
  	{
		testResult=SDL_UTILS_enable_cache_event_bus_test();

		if (testResult != SDL_PASS)
		{
			DebugP_log("\n SDL_UTILS_enable_cache_event_bus API test failed on line no: %d\r\n", __LINE__);
			testResult = -1;
		}
	}

	return (testResult);

}

int32_t sdl_apiNegTest(void)
{
    int32_t testResult=0;

    /*Read all R5F cpu static registers with negative arguments*/
    testResult = SDL_CPU_staticRegisterRead(NULL);

    if (testResult==SDL_PASS)
    {
        DebugP_log("\n SDL_CPU_staticRegisterRead API Neg test failed on line no: %d\r\n", __LINE__);
        testResult = -1;
    }
    else
    {
        testResult=SDL_PASS;
    }

    return (testResult);

}

/* Nothing past this point */
