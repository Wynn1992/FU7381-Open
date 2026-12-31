/*
 * Copyright (c) 2021-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : Scope.c
 * Author        : Summer
 * Date          : 2021-11-15
 * Description   : Base function for scope control.
 *
 * Record        :
 * V1.0, 2021-11-15, Summer: Created file
 */



/********************************************************************************
* Header Definition
********************************************************************************/
#include "Scope.h"
#if (HARDWARE_VERSION == HARDWARE_LOWVOL_SERVO_SWITCH)
#include "Parameter.h"
#include "user_mb_app.h"
#endif


/********************************************************************************
* Macro & Structure Definition
*******************************************************************************/
typedef struct
{
	uint16 ScopeCtrl;
	uint16 Counter;
	uint16 SamNum;
	int16 ArrayPointer;
	uint8 Mode; // Single or Continuous
	uint16 HalfSampleNum;
	uint16 AllSampleNum;
	uint16 SampleStatus;
	uint16 BufferStatus;
	// trigger sample
	uint8 TriggerMode; // 0-Close, 1-Open
	uint8 TriggerSwitch; // 0-Close, 1-Open
	uint8 TriggerChannel;
	uint8 TriggerBits; // 0-16 bit, 1-32 bit
	uint8 TriggerDirection; // 0-Equal, 1-Rising, 2-Falling, 3-Rising/Falling
	int32 CompareLevel;
	int32 CompareLevelLatch;
	uint8 CompareLevelFlag;
	int16 ArrayOffset;
	ScopeCfgTypeDef* pCfg;
} ScopeCtrlTypeDef;


ScopeCtrlTypeDef     mcScopeCtrl;


/********************************************************************************
* Internal Routine Prototypes
********************************************************************************/

/**
 * @brief      Initialize Scope.
 * @param[in]  cfg    示波器配置参数
 * @param[in]  pTrigStatus    示波器触发采样状态
 * @return     示波器采样状态
 */
uint16 Scope_UpdateMode(ScopeCfgTypeDef* cfg, uint16* pTrigStatus)
{		
	uint8 i, j;
	uint16 scopeCtrl = *cfg->pScopeCtrl;
	
	mcScopeCtrl.pCfg = cfg;
	if(!GetReg(mcScopeCtrl.ScopeCtrl, SCOPE_EN) && GetReg(scopeCtrl, SCOPE_EN)) // rising edge
	{
		mcScopeCtrl.SampleStatus = SAMPLESTATUS_IDLE;
		Delay_ms(2); // Wait Scope_DoSample stop
		for (i = 51; i > 0; i--)
		{
			for (j = 100; j > 0; j--)
			{
				asm volatile("nop");
			}
		}

		memset(&mcScopeCtrl, 0, sizeof(ScopeCtrlTypeDef));
		mcScopeCtrl.pCfg = cfg;		
		mcScopeCtrl.Mode = ReadBit(scopeCtrl, SCOPE_MODE);

		mcScopeCtrl.HalfSampleNum = mcScopeCtrl.pCfg->ScopeNum >> (1 - mcScopeCtrl.Mode);
		mcScopeCtrl.AllSampleNum = mcScopeCtrl.HalfSampleNum << 1;
		
		// Trigger Setting
		if (mcScopeCtrl.pCfg->pScopeTriAddr16 == NULL || !GetReg(scopeCtrl, SCOPE_TRIGEN))
		{
			mcScopeCtrl.TriggerMode = 0; // Close
		}
		else
		{
			mcScopeCtrl.TriggerMode = 1; // Open
		}
		
		mcScopeCtrl.TriggerBits = GetReg(scopeCtrl, SCOPE_TRIGBITS); // 0-16 bit, 1-32 bit
		mcScopeCtrl.TriggerDirection = GetReg(scopeCtrl, SCOPE_TRIGDIR); // 0-Equal, 1-Rising, 2-Falling, 3-Rising/Falling
		
		*pTrigStatus = 0;
		
		if(mcScopeCtrl.pCfg->Channel == 0 || mcScopeCtrl.pCfg->Channel * mcScopeCtrl.pCfg->ScopeNum > mcScopeCtrl.pCfg->BufferSize)
			mcScopeCtrl.SampleStatus = SAMPLESTATUS_ERROR;
	} 
	
	// Start Sampling
	if (!GetReg(mcScopeCtrl.ScopeCtrl, SCOPE_START) && GetReg(scopeCtrl, SCOPE_START) &&
		GetReg(scopeCtrl, SCOPE_EN)) // rising edge
	{
		*pTrigStatus = 0;
		mcScopeCtrl.SamNum = 0;
		mcScopeCtrl.TriggerSwitch = mcScopeCtrl.TriggerMode;
		if (mcScopeCtrl.SampleStatus == SAMPLESTATUS_IDLE)
		{
			mcScopeCtrl.ArrayPointer = 0;
			mcScopeCtrl.SampleStatus = SAMPLESTATUS_SAMPLE;
		}	
	}
	else if(!GetReg(scopeCtrl, SCOPE_START)) // low level
	{
		mcScopeCtrl.SampleStatus = SAMPLESTATUS_IDLE;
		mcScopeCtrl.BufferStatus = BUFFERSTATUS_EMPTY;	
	} 

    mcScopeCtrl.ScopeCtrl = scopeCtrl;
    
	return mcScopeCtrl.BufferStatus + mcScopeCtrl.SampleStatus;
}


/**
 * @brief      每隔固定的时间更新示波器采样
 * @param[in]  pTrigStatus    示波器触发采样状态
 * @return     示波器采样状态
 */
uint16 Scope_DoSample(uint16* pTrigStatus)
{		
	// Scope Sampling
	if(mcScopeCtrl.SampleStatus == SAMPLESTATUS_SAMPLE)
	{
		if(mcScopeCtrl.Counter > 0)        // Scope Counter
			mcScopeCtrl.Counter--;   
		else
		{
			mcScopeCtrl.Counter = mcScopeCtrl.pCfg->ScopeInterval;

			int i = 0;
			for (i = 0; i < mcScopeCtrl.pCfg->Channel; i++)
			{
#if (HARDWARE_VERSION == HARDWARE_LOWVOL_SERVO_SWITCH)
				mcScopeCtrl.pCfg->pScopeData[mcScopeCtrl.ArrayPointer % S_REG_SCOPE_PHYS_NREGS] = *mcScopeCtrl.pCfg->pScopeAddr[i];
				mcScopeCtrl.ArrayPointer++;
#else
				mcScopeCtrl.pCfg->pScopeData[mcScopeCtrl.ArrayPointer++] = *mcScopeCtrl.pCfg->pScopeAddr[i];
#endif
			}
			// 1,2,3,4,5,6应是S_REG_SCOPE_NREGS的正因数
			if (mcScopeCtrl.ArrayPointer >= mcScopeCtrl.pCfg->BufferSize)
				mcScopeCtrl.ArrayPointer = 0;
				
			mcScopeCtrl.SamNum++;
			if (mcScopeCtrl.TriggerSwitch) // Trigger work and not done
			{
				mcScopeCtrl.CompareLevelLatch = mcScopeCtrl.CompareLevel;
				if (!mcScopeCtrl.TriggerBits) // 16bit
				{
					mcScopeCtrl.CompareLevel = *mcScopeCtrl.pCfg->pScopeTriAddr16;
				}
				else // 32bit
				{
					mcScopeCtrl.CompareLevel = *mcScopeCtrl.pCfg->pScopeTriAddr32;
				}

				if (!mcScopeCtrl.CompareLevelFlag) // First time
				{
					mcScopeCtrl.CompareLevelLatch = mcScopeCtrl.CompareLevel;
					mcScopeCtrl.CompareLevelFlag = 1;
				}
				if ((mcScopeCtrl.TriggerDirection == SCOPE_TRIGDIR_EQUAL && mcScopeCtrl.CompareLevel == mcScopeCtrl.pCfg->TriggerLevel) ||
					((mcScopeCtrl.TriggerDirection & SCOPE_TRIGDIR_RISING) && mcScopeCtrl.CompareLevelLatch < mcScopeCtrl.pCfg->TriggerLevel && 
					mcScopeCtrl.CompareLevel >= mcScopeCtrl.pCfg->TriggerLevel) ||
					((mcScopeCtrl.TriggerDirection & SCOPE_TRIGDIR_FALLING) && mcScopeCtrl.CompareLevelLatch > mcScopeCtrl.pCfg->TriggerLevel && 
					mcScopeCtrl.CompareLevel <= mcScopeCtrl.pCfg->TriggerLevel))
				{ 
					if (mcScopeCtrl.SamNum > mcScopeCtrl.pCfg->TriggerPrePoints)
					{
						mcScopeCtrl.SamNum = mcScopeCtrl.pCfg->TriggerPrePoints + 1;
						if (mcScopeCtrl.SamNum >= mcScopeCtrl.pCfg->ScopeNum)
							mcScopeCtrl.SamNum = mcScopeCtrl.pCfg->ScopeNum - 1;
						mcScopeCtrl.ArrayOffset = mcScopeCtrl.ArrayPointer - mcScopeCtrl.SamNum * mcScopeCtrl.pCfg->Channel;
						if (mcScopeCtrl.ArrayOffset < 0)
							mcScopeCtrl.ArrayOffset += mcScopeCtrl.pCfg->BufferSize;
					}	
					else // sample number is less than TriggerPrePoints
					{
						mcScopeCtrl.ArrayOffset = 0;
					}
					*pTrigStatus = 0x8000 + mcScopeCtrl.ArrayOffset;
					mcScopeCtrl.TriggerSwitch = 0;
				}
			}
			else
			{
				if (mcScopeCtrl.SamNum == mcScopeCtrl.HalfSampleNum)
				{
					mcScopeCtrl.BufferStatus = BUFFERSTATUS_HALFREADY;
				}
				else if (mcScopeCtrl.SamNum == mcScopeCtrl.AllSampleNum)
				{
					mcScopeCtrl.SamNum = 0;
					mcScopeCtrl.BufferStatus = BUFFERSTATUS_ALLREADY;
					if (mcScopeCtrl.Mode == SINGLESAMPLE) // Single Sample
					{
						mcScopeCtrl.SampleStatus = SAMPLESTATUS_OVER;
					}
					else
					{
						mcScopeCtrl.ArrayPointer = mcScopeCtrl.ArrayOffset;
					}
				}
			}
		}
	}	
	
	return mcScopeCtrl.BufferStatus + mcScopeCtrl.SampleStatus;
}



/**
 * @brief      判断示波器采样是否完成
 * @param[in]  usRegAddress    示波器采样的起始位置
 * @return     示波器采样完成状态
 */
uint8 Scope_GetDataReadyFlag(uint16 usRegAddress)
{
	return ((GetReg(mcScopeCtrl.pCfg->ScopeCtrl, SCOPE_MODE) && ((usRegAddress == mcScopeCtrl.ArrayOffset // CONTINUOUSSAMPLE && half full
		&& mcScopeCtrl.BufferStatus == BUFFERSTATUS_HALFREADY)
		|| (usRegAddress != mcScopeCtrl.ArrayOffset // CONTINUOUSSAMPLE && full
		&& mcScopeCtrl.BufferStatus == BUFFERSTATUS_ALLREADY)))
		|| (!GetReg(mcScopeCtrl.pCfg->ScopeCtrl, SCOPE_MODE) && usRegAddress == mcScopeCtrl.ArrayOffset
		&& mcScopeCtrl.BufferStatus == BUFFERSTATUS_ALLREADY && mcScopeCtrl.SampleStatus == SAMPLESTATUS_OVER)); // SINGLESAMPLE && full
}