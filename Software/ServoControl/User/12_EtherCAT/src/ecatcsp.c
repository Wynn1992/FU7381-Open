/********************************************************************************
 * Copyright (C), 2024, Fortior Technology Co., Ltd.
 *
 * File Name     : ecatcsp.c
 * Author        : Fortiortech Appliction Team
 * Date          : 2024-05-21
 * Description   : EtherCAT CSP Interpolation
 * Version       : 1.0
 * Record        :
 * V1.0          : 2024-05-21
 ********************************************************************************/

/********************************************************************************
 * Header Definition
 ********************************************************************************/
#include "ecatcsp.h"
#include <Myproject.h>

#if EXCTRL_ECAT_ENABLED || EXCTRL_CANOPEN_ENABLED || COMM_CAN_PDO_ENABLED
/********************************************************************************
* Macro & Structure Definition
*******************************************************************************/
EcatCSPTypeDef EcatCSPVar;
FbPosFactorTypeDef FbPosFactor;


/**
 * @brief      参数初始化
 */
void ECATCSP_Init(void)
{
	EcatCSPVar.InitLock = 1;
	
	FbPosFactor.Remainder = 0;
	FbPosFactor.Numerator = (((uint32)usSRegHoldBuf[ENCRES_H] << 16) + usSRegHoldBuf[ENCRES_L]) * usSRegHoldBuf[FBDEN];
	FbPosFactor.Denominator = ((uint32)usSRegHoldBuf[FBNUM_H] << 16) + usSRegHoldBuf[FBNUM_L];
	
	EcatCSPVar.SYNCPeriodRatio = (uint32)usSRegInBuf[FBSYNCACT] * POSCTRL_FREQUENCY / ((uint16)1000);
	EcatCSPVar.InterpltOutput = CiA402_TargetPosition;
//	EcatCSPVar.InterpltOutput = PosUserUnit2EncUnit(&FbPosFactor, CiA402_TargetPosition);
	EcatCSPVar.InterpltInputLatch = CiA402_TargetPosition;
			
	EcatCSPVar.InterpltIncPer = 0;
	EcatCSPVar.InterpltIncPerLatch = 0;
	EcatCSPVar.InterpltDltRef = 0;
	EcatCSPVar.ExcCnt = 0;
	
	EcatCSPVar.InitLock = 0;
}


/**
 * @brief      参数复位
 */
void ECATCSP_Reset(void)
{
	EcatCSPVar.InterpltInputLatch = CiA402_TargetPosition;
	EcatCSPVar.InterpltOutput = CiA402_TargetPosition;
	EcatCSPVar.InterpltIncPer = 0;
	EcatCSPVar.InterpltIncPerLatch = 0;
}

/**
 * @brief      计算线性插补位置指令
 * @return     每个插补周期的插补结果
 */
int32 ECATCSP_PosCmd(void)
{   
	int32 Temp;
	
	if (usSRegInBuf[FBOPMODE] == CYCLIC_SYNC_POSITION_MODE && mcFocCtrl.PosLoopEnable)
	{
		if (EcatCSPVar.SYNCPeriodRatio == 0 || EcatCSPVar.InitLock == 1)	  //当同步周期为0时，退出程序，返回0
		{
			return 0;
		}

		if(EcatCSPVar.ExcCnt > 1)
		{
			EcatCSPVar.ExcCnt--;
		}
		else
		{
			EcatCSPVar.ExcCnt = EcatCSPVar.SYNCPeriodRatio;
			
			EcatCSPVar.InterpltDltRef = CiA402_TargetPosition - EcatCSPVar.InterpltOutput;
	//		EcatCSPVar.InterpltDltRef = PosUserUnit2EncUnit(&FbPosFactor, EcatCSPVar.InterpltDltRef);
			EcatCSPVar.InterpltInputLatch = CiA402_TargetPosition;

			EcatCSPVar.InterpltIncPer = 0;
			EcatCSPVar.InterpltIncPerLatch = 0;	
		}
		
		EcatCSPVar.InterpltIncPer += EcatCSPVar.InterpltDltRef; 
		Temp = EcatCSPVar.InterpltIncPer / EcatCSPVar.SYNCPeriodRatio;
		EcatCSPVar.InterpltOutput += Temp - EcatCSPVar.InterpltIncPerLatch;
		EcatCSPVar.InterpltIncPerLatch = Temp;
	}
	else
	{
		EcatCSPVar.InterpltInputLatch = CiA402_TargetPosition;
		EcatCSPVar.InterpltOutput = CiA402_TargetPosition;
		EcatCSPVar.InterpltIncPer = 0;
		EcatCSPVar.InterpltIncPerLatch = 0;
	}
	return EcatCSPVar.InterpltOutput;
}



/**
 * @brief      将用户单位转化成编码器单位
 * @param[in]  posFactor.InPut    输入量
 * @param[in]  posFactor.Remainder    计算余数
 * @param[in]  posFactor.Numerator
 * @param[in]  posFactor.Denominator
 * @return     Result
 */ 
int32 PosUserUnit2EncUnit(FbPosFactorTypeDef * posFactor, int32 posInput)
{
	int64 Sum = 0;
	int32 Result = 0;

	if (posFactor->Denominator == 0)
	{
		return 0;
	}

	//输入指令
	posFactor->InPut = posInput;

	//计算放大后的位置指令加上上次的余数
	Sum = ((int64)posFactor->InPut) * ((int64)posFactor->Numerator);
	Sum += (int64)posFactor->Remainder;

	//计算单位转换后的位置指令
	Result = (Sum / posFactor->Denominator);

	//计算余数
	posFactor->Remainder = Sum - (int64)Result * posFactor->Denominator;

	return Result;
}


/**
 * @brief      将编码器单位转化成用户单位
 * @param[in]  posFactorInv.InPut    输入量
 * @param[in]  posFactorInv.Remainder    计算余数
 * @param[in]  posFactorInv.Numerator
 * @param[in]  posFactorInv.Denominator
 * @return     Result
 */ 
int32 PosEncUnit2UserUnit(FbPosFactorTypeDef * posFactorInv, int32 posInput)
{
	int32 Result = 0;
	int64 Temp = 0;

	if (posFactorInv->Numerator == 0)
	{
		return 0;
	}

	posFactorInv->InPut = posInput;

	Temp = (int64) posFactorInv->InPut * posFactorInv->Denominator;

	Temp = Temp / posFactorInv->Numerator;

	Result = (int32) Temp;

	return Result;
}
#endif // #if EXCTRL_ECAT_ENABLED || EXCTRL_CANOPEN_ENABLED || COMM_CAN_PDO_ENABLED