/*
 * Copyright (c) 2024-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : MotorParaEstimate.c
 * Author        : wynn.wang
 * Date          : 2024-12-02
 * Description   : 电机参数辨识
 *
 * Record        :
 * V1.0, 2024-12-02, wynn.wang: Created file
 */

/********************************************************************************
 * Header Definition
 ********************************************************************************/
#include "MotorParaEstimate.h"


/********************************************************************************
 * Macro & Structure Definition
 *******************************************************************************/

/*! \brief If the <em>identify resistance in open or closed loop</em> function should be enabled. */
#define EST_FUNC_RESISTANCE_OPENLOOP_ENABLED            ( 1 )


// identify mode
#define IDENTIFY_MR							( 0 ) // 通过D轴辨识电阻
#define IDENTIFY_MLD						( 1 )
#define IDENTIFY_MLQ						( 2 )
#define IDENTIFY_MR_IQ						( 3 ) // 通过Q轴辨识电阻

#define IDENTIFY_MRESTTIMES					( 2 )   // 电阻辨识打电流次数，最少2次
#define IDENTIFY_MRESTOPENTIMES				( 6 )   // 电阻辨识打电压次数，最少2次

#define IDENTIFY_UAMPDELTA					( 1000 ) // 电感辨识Ud/Uq每次增加值
#define IDENTIFY_FREQDELTA					( 1000 ) // 电感辨识频率每次减小值，单位0.1Hz


typedef struct
{
	uint8 StartFlag;
	uint8 FinishFlag;
	uint8 State;
	uint8 NextState;
	uint8 TryCounter;
	uint16 TimeCounter;
	uint16 ElecAng;
	uint16 ElecAngTarget;
	int16 IStart;
	int16 IEnd;
	int16 IDelta;
	int16 IStep;
	int16 IdRef;
	int16 HoldTime;

	int16 UAmp;
	int16 UAmpDelta;
	int16 UAmpTarget;
	int16 DeltaAngle;
	int16 Delta2Angle;
	int16 Freq;
	int16 MaxIAmp;
	int16 Theta;
	int16 Sinout;
	int16 SinoutLatch;

	MotorEstCfgTypeDef* pCfg;

} MotorEstTypeDef;


typedef void(*pvMotorEstStart)(void);



pvMotorEstStart pvMotor_Est_Start;
MotorEstTypeDef mc_ParamEst;

/********************************************************************************
 * Internal Routine Prototypes
 ********************************************************************************/


/**
 * @brief      初始化电机参数辨识
 * @param[in]  cfg    配置参数
 */
void Motor_Identify_ParamInit(MotorEstCfgTypeDef * cfg)
{
	memset(&mc_ParamEst, 0, sizeof(MotorEstTypeDef));
	
	mc_ParamEst.pCfg = cfg;
	mc_ParamEst.IStart = mc_ParamEst.pCfg->IAmp;

	switch (mc_ParamEst.pCfg->Mode)
	{
	case IDENTIFY_MR:
#if EST_FUNC_RESISTANCE_OPENLOOP_ENABLED > 0
		*mc_ParamEst.pCfg->pFocThetaFlag = 1;     // lock the NFOC_THETAH
		mc_ParamEst.ElecAng = DEGREE_30;
		mc_ParamEst.ElecAngTarget = mc_ParamEst.ElecAng;
		NFOC_THETAH = mc_ParamEst.ElecAng;
		mc_ParamEst.IStep = mc_ParamEst.IStart >> 7;
		if (mc_ParamEst.IStep <= 0)
			mc_ParamEst.IStep = 1;
		mc_ParamEst.HoldTime = mc_ParamEst.pCfg->RTime;
		
		pvMotor_Est_Start = Motor_Resistance_Identify_OpenLoop_realize;
		break;
#endif

#if MOTOR_VCM_ENABLED > 0
	case IDENTIFY_MR_IQ:
#endif
		
#if EST_FUNC_RESISTANCE_OPENLOOP_ENABLED == 0 || MOTOR_VCM_ENABLED > 0
		*mc_ParamEst.pCfg->pFocThetaFlag = 1;     // lock the NFOC_THETAH
		mc_ParamEst.IEnd = ((int32)mc_ParamEst.IStart * mc_ParamEst.pCfg->IMinRatio) >> 10;
		mc_ParamEst.IDelta = (mc_ParamEst.IStart - mc_ParamEst.IEnd) / (IDENTIFY_MRESTTIMES - 1);
		mc_ParamEst.IStep = mc_ParamEst.IStart >> 7;
		if (mc_ParamEst.IStep <= 0)
			mc_ParamEst.IStep = 1;
		mc_ParamEst.HoldTime = mc_ParamEst.pCfg->RTime;
		pvMotor_Est_Start = Motor_Resistance_Identify_ClosedLoop_realize;
		break;
#endif
	case IDENTIFY_MLQ:
	case IDENTIFY_MLD:
		set_csr(DRV1_FCR0, NVQDIS); // Q轴PI禁止使能
		set_csr(DRV1_FCR0, NVDDIS); // D轴PI禁止使能
		NFOC_DUKH = 0;
		NFOC_QUKH = 0;

		mc_ParamEst.HoldTime = mc_ParamEst.pCfg->LTime;
		mc_ParamEst.UAmp = mc_ParamEst.pCfg->UMin;
		mc_ParamEst.UAmpDelta = mc_ParamEst.pCfg->UDelta;
		mc_ParamEst.Freq = mc_ParamEst.pCfg->FreqMax; // 初始频率
		
		mc_ParamEst.DeltaAngle = ((uint32)mc_ParamEst.Freq << 16) / 10 / mc_ParamEst.pCfg->CurFileFreq + 1;
		mc_ParamEst.Delta2Angle = ((uint32)mc_ParamEst.pCfg->FreqDelta << 16) / 10 / mc_ParamEst.pCfg->CurFileFreq;
		mc_ParamEst.IEnd = mc_ParamEst.HoldTime; // 电感辨识结束段的信号时间

		pvMotor_Est_Start = Motor_Inductance_Identify_realize;
		break;
		
	default:
		break;
	}

}

/**
 * @brief      执行电机参数辨识，在1ms里运行
 */
void Motor_Identify_realize(void)
{
	//	if (mcFocCtrl.State_Count <= 2)  // TimeOut
	//	{
	//		mcFaultSource = FaultPhaseFindFailed;
	//		FaultProcess();
	//	}

	if (mc_ParamEst.StartFlag == 0) // 启动加个延时
	{
		mc_ParamEst.TimeCounter++;
		if (mc_ParamEst.TimeCounter > 20)
		{
			mc_ParamEst.TimeCounter = 0;
			mc_ParamEst.StartFlag = 1;
		}
	}
	else
	{
		pvMotor_Est_Start();
	}
}

/**
 * @brief      电阻参数辨识（开环）
 */
void Motor_Resistance_Identify_OpenLoop_realize(void)
{
	if (mc_ParamEst.State == 0)  // Increase IdRef
	{
		mc_ParamEst.IdRef += mc_ParamEst.IStep;
		if (mc_ParamEst.IdRef >= mc_ParamEst.IStart)
		{
			mc_ParamEst.IdRef = mc_ParamEst.IStart;
			mc_ParamEst.State = 1;
		}
		
		*mc_ParamEst.pCfg->pIdRef = mc_ParamEst.IdRef;
	}
	else if (mc_ParamEst.State == 1)
	{
		mc_ParamEst.TimeCounter++;
		if (mc_ParamEst.TimeCounter > mc_ParamEst.HoldTime) // Wait current stable
		{
			mc_ParamEst.TimeCounter = 0;
			mc_ParamEst.IStart = *mc_ParamEst.pCfg->pUd;
			mc_ParamEst.IEnd = ((int32)mc_ParamEst.IStart * mc_ParamEst.pCfg->IMinRatio) >> 10;
			mc_ParamEst.UAmpDelta = (mc_ParamEst.IEnd - mc_ParamEst.IStart) >> 7;
			if (mc_ParamEst.UAmpDelta == 0)
			{
				mc_ParamEst.UAmpDelta = 1;
				if(mc_ParamEst.IEnd > mc_ParamEst.IStart)
					mc_ParamEst.UAmpDelta = -1;
			}

			*mc_ParamEst.pCfg->pIdRef = 0;
			*mc_ParamEst.pCfg->pIqRef = 0;
			Delay_ms(2); // Wait until IDREF and IQREF work
			// Switch to Open Loop
			set_csr(DRV1_FCR0, NVQDIS); // Q轴PI禁止使能
			set_csr(DRV1_FCR0, NVDDIS); // D轴PI禁止使能
			NFOC_DUKH = 0;
			NFOC_QUKH = 0;
			NFOC_CVDUK = 0;
			NFOC_CVQUK = 0;
			
			mc_ParamEst.UAmp = mc_ParamEst.IStart;
			mc_ParamEst.State = 2;
		}
	}
	else if (mc_ParamEst.State == 2)
	{
		mc_ParamEst.TimeCounter++;
		if (mc_ParamEst.TimeCounter > mc_ParamEst.HoldTime || mc_ParamEst.TryCounter == 0)
		{
			mc_ParamEst.TimeCounter = 0;
			if (mc_ParamEst.TryCounter++ >= IDENTIFY_MRESTOPENTIMES)
			{
				mc_ParamEst.UAmp = 0;
				mc_ParamEst.State = 4;
			}
			else
			{
				if (mc_ParamEst.TryCounter % 2 != 0)
				{
					mc_ParamEst.UAmpTarget = mc_ParamEst.IStart;
					if (mc_ParamEst.TryCounter > 1)
					{
						mc_ParamEst.ElecAngTarget += DEGREE_120;
					}
				}
				else
				{
					mc_ParamEst.UAmpTarget = mc_ParamEst.IEnd;
				}
				mc_ParamEst.UAmpDelta = -mc_ParamEst.UAmpDelta;
				mc_ParamEst.State = 3;
			}	
		}	
	}
	else if (mc_ParamEst.State == 3)  // Increase IdRef
	{
		// 电角度变化
		mc_ParamEst.ElecAng += 170;
		if (mc_ParamEst.ElecAng >= mc_ParamEst.ElecAngTarget)
		{
			mc_ParamEst.ElecAng = mc_ParamEst.ElecAngTarget;
		}
		NFOC_THETAH = mc_ParamEst.ElecAng;
		
		// 电压变化
		if ((mc_ParamEst.UAmp <= mc_ParamEst.UAmpTarget && 
			mc_ParamEst.UAmp + mc_ParamEst.UAmpDelta >= mc_ParamEst.UAmpTarget) ||
			(mc_ParamEst.UAmp >= mc_ParamEst.UAmpTarget &&
			mc_ParamEst.UAmp + mc_ParamEst.UAmpDelta <= mc_ParamEst.UAmpTarget))
		{
			mc_ParamEst.UAmp = mc_ParamEst.UAmpTarget;
		}
		else
		{
			mc_ParamEst.UAmp += mc_ParamEst.UAmpDelta;
		}
		
		if (mc_ParamEst.ElecAng == mc_ParamEst.ElecAngTarget && mc_ParamEst.UAmp == mc_ParamEst.UAmpTarget)
		{
			mc_ParamEst.State = 2;
		}
		
		*mc_ParamEst.pCfg->pIdRef = mc_ParamEst.IdRef;
	}
	else // if (mc_ParamEst.State == 4)
	{
		*mc_ParamEst.pCfg->pFocThetaFlag = 0;
		mc_ParamEst.FinishFlag = 1;
		*mc_ParamEst.pCfg->pStatus = 0;
	}
}


/**
 * @brief      电阻参数辨识（闭环）
 */
void Motor_Resistance_Identify_ClosedLoop_realize(void)
{
	if (mc_ParamEst.State == 0)  // Increase IdRef
	{
		mc_ParamEst.IdRef += mc_ParamEst.IStep;
		if (mc_ParamEst.IdRef >= mc_ParamEst.IStart)
		{
			mc_ParamEst.IdRef = mc_ParamEst.IStart;
			mc_ParamEst.State = 1;
		}
	}
	else if (mc_ParamEst.State == 1)
	{
		mc_ParamEst.TimeCounter++;
		if (mc_ParamEst.TimeCounter > mc_ParamEst.HoldTime)
		{
			mc_ParamEst.TimeCounter = 0;
			if (mc_ParamEst.IdRef - mc_ParamEst.IDelta >= mc_ParamEst.IEnd)
			{
				mc_ParamEst.IdRef -= mc_ParamEst.IDelta;
			}
			else
			{
				mc_ParamEst.State = 2;
			}
		}
	}
	else if (mc_ParamEst.State == 2)
	{
		mc_ParamEst.IdRef = 0;
		*mc_ParamEst.pCfg->pFocThetaFlag = 0;
		*mc_ParamEst.pCfg->pStatus = 1;
		mc_ParamEst.TimeCounter++;
		if (mc_ParamEst.TimeCounter > 20)
		{
			mc_ParamEst.TimeCounter = 0;
			mc_ParamEst.State = 3;
		}
	}
	else // if (mc_ParamEst.State == 3)
	{
		mc_ParamEst.FinishFlag = 1;
		*mc_ParamEst.pCfg->pStatus = 0;
	}

	if (mc_ParamEst.pCfg->Mode == IDENTIFY_MR)
		*mc_ParamEst.pCfg->pIdRef = mc_ParamEst.IdRef;
	else // if (mc_ParamEst.pCfg->Mode == IDENTIFY_MR_IQ)
		*mc_ParamEst.pCfg->pIqRef = mc_ParamEst.IdRef;
}


/**
 * @brief      电感参数辨识
 */
void Motor_Inductance_Identify_realize(void)
{
	switch (mc_ParamEst.State)
	{
	case 0:
		mc_ParamEst.State = 1;
		mc_ParamEst.NextState = 1;
		break;

	case 1:
		mc_ParamEst.TimeCounter++;
		if (mc_ParamEst.TimeCounter == 1 && mc_ParamEst.NextState == 2)
		{
			*mc_ParamEst.pCfg->pStatus = mc_ParamEst.Freq; // 给上位机一个成功信号
		}
		else if (mc_ParamEst.TimeCounter > mc_ParamEst.HoldTime)
		{
			mc_ParamEst.TimeCounter = 0;
			mc_ParamEst.State = mc_ParamEst.NextState;

			if (mc_ParamEst.MaxIAmp >= mc_ParamEst.IStart)
			{
				mc_ParamEst.NextState = 2;
				mc_ParamEst.HoldTime = mc_ParamEst.IEnd;
			}
			else
			{
				mc_ParamEst.NextState = 1;
				mc_ParamEst.MaxIAmp = 0;
				mc_ParamEst.UAmp += mc_ParamEst.UAmpDelta;
				if (mc_ParamEst.UAmp >= mc_ParamEst.pCfg->UMax)
				{
					mc_ParamEst.UAmp = mc_ParamEst.pCfg->UMax;
					if (mc_ParamEst.Freq - mc_ParamEst.pCfg->FreqDelta > mc_ParamEst.pCfg->FreqMin)
					{
						mc_ParamEst.Freq -= mc_ParamEst.pCfg->FreqDelta;
						mc_ParamEst.DeltaAngle -= mc_ParamEst.Delta2Angle;
					}
					else
					{
						mc_ParamEst.NextState = 2;
						mc_ParamEst.HoldTime = mc_ParamEst.IEnd;
					}
				}
			}
		}
		break;

	case 3:
		mc_ParamEst.FinishFlag = 1;
		*mc_ParamEst.pCfg->pStatus = 0;
		break;

	}
}


/**
 * @brief      执行电机参数辨识，放在载波中断里
 */
void Motor_Identify_realize_Isr(void)
{
	int16 ICur = 0;
	if (mc_ParamEst.pCfg->Mode == IDENTIFY_MR && mc_ParamEst.State >= 2)
	{
		if (mc_ParamEst.pCfg->CVMode == 0)
		{
			NFOC_DUKH = mc_ParamEst.UAmp;
		}
		else
		{
			NFOC_CVDUK = mc_ParamEst.UAmp; // CVDUK需要在中断里更新
		}
	}
	else if ((mc_ParamEst.pCfg->Mode == IDENTIFY_MLD || mc_ParamEst.pCfg->Mode == IDENTIFY_MLQ) &&
		(mc_ParamEst.State == 1 || mc_ParamEst.State == 2))
	{
		mc_ParamEst.SinoutLatch = mc_ParamEst.Sinout;
		mc_ParamEst.Theta += mc_ParamEst.DeltaAngle;
		mc_ParamEst.Sinout = SinCalc(mc_ParamEst.Theta, mc_ParamEst.UAmp);

		if (mc_ParamEst.State == 2 && mc_ParamEst.Sinout * mc_ParamEst.SinoutLatch <= 0)
		{
			mc_ParamEst.Sinout = 0;
			mc_ParamEst.State = 3; // State=2是令U到0附近停下来，降低停顿的声音
		}

		if (mc_ParamEst.pCfg->Mode == IDENTIFY_MLD)
		{
			if (mc_ParamEst.pCfg->CVMode == 0)
			{
				NFOC_DUKH = mc_ParamEst.Sinout;
			}
			else
			{
				NFOC_CVDUK = mc_ParamEst.Sinout;
			}
			ICur = NFOC_ID;
		}
		else if (mc_ParamEst.pCfg->Mode == IDENTIFY_MLQ)
		{
			if (mc_ParamEst.pCfg->CVMode == 0)
			{
				NFOC_QUKH = mc_ParamEst.Sinout;
			}
			else
			{
				NFOC_CVQUK = mc_ParamEst.Sinout;
			}
			ICur = NFOC_IQ;
		}

		if (mc_ParamEst.TimeCounter > 50)
		{
			ICur = ABS(ICur);
			if (mc_ParamEst.MaxIAmp < ICur)
				mc_ParamEst.MaxIAmp = ICur;
		}
	}
	*mc_ParamEst.pCfg->pId = NFOC_ID;
	*mc_ParamEst.pCfg->pUd = NFOC_UDFIN;
	*mc_ParamEst.pCfg->pUq = NFOC_UQFIN;
}


/**
 * @brief      返回辨识完成标志位
 */
uint8 Motor_Identify_GetFinishFlag(void)
{
	return mc_ParamEst.FinishFlag;
}