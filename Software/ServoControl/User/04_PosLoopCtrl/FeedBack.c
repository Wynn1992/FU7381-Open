/*
 * Copyright (c) 2025-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : Feedback.c
 * Author        : wynn.wang
 * Date          : 2025-01-16
 * Description   : Full closed loop control Function
 *
 * Record        :
 * V1.0, 2025-01-16, wynn.wang: Created file
 */



/********************************************************************************
 * Header Definition
 ********************************************************************************/
#include "FeedBack.h"


// Mode
#define FEEDBACKONMOTOR				( 0 )	// 电机反馈
#define FEEDBACKONLOAD				( 1 )   // 负载反馈
#define FEEDBACKSWITCH				( 2 )   // 内外环切换

/* ------ FeedBack Type ------ */
/* ------ 静态结构体用于固定值的变量，不清除 ------ */
typedef struct
{
	uint8 FeedBackSwitchFlag;     // 切换标志位  0:内环 1:外环
	uint8 FeedBackSwitching;      // 1:正在切换  0:切换完成
	uint8 SwitchFlagLatch;        // FeedBackSwitchFlag的锁存变量
	uint8 OnLoadFlag;             // 1:工作在外环  0:工作在内环
	uint8 LoadPosFdbFirFlg;		  // 第一次锁存外环位置反馈

	int32 LoadActualAngleLast;
	int32 ActualAngleBase;

	int64 LoadToMotorCoef;	      // 外环向内环的转换系数
	int64 MotorToLoadCoef;        // 内环向外环的转换系数

} FeedBackStaticTypedf;

/* ------ 动态结构体用于实时变化的变量，需要清除 ------ */
typedef struct
{
	uint8 MixErrOverFlag;         // 混合偏差过大报警标志位

	int32 LoadThetaErr;           // 外环位置偏差
	int32 LoadThetaErrLast;
	int32 MotorThetaErr;          // 内环位置偏差
	int32 MixThetaErr;            // 混合偏差
	int32 LoadThetaFdb;           // 外环位置反馈增量
	int32 ActualAngleFdb;         // 外环位置反馈增量
	int32 ActualAngle;            // 内环实时位置增量(外环单位)
	int32 MotorThetaErrLast;
	int64 MotorToLoadCoefRem;
	
} FeedBackEvalTypedf;

typedef struct
{
	FeedBackStaticTypedf Static;
	FeedBackEvalTypedf Eval;
	PosLowPassFiltTypedef* Filter;
	uint8 FilterMem[POSLPFILT_MEM_SIZE];
	const FeedBackCfgTypedef* pCfg;
} FeedBackTypedf;

/********************************************************************************
 * Macro & Structure Definition
 *******************************************************************************/
FeedBackTypedf FeedBack;

/********************************************************************************
 * Internal Routine Prototypes
 ********************************************************************************/
void FeedBackOnLoad_Init(const FeedBackCfgTypedef* cfg);
void FeedBackOnLoad_Clr(void);
void FeedBackOnLoad_Update();
void LoadThetaErrCalc_realize(int32 TargetRef);
int32 LoadPosErrCalc_realize(int32 TargetAngle);
int32 PosErrCalc_realize();
int32 FeedBackMixErrCheck();
int32 LoadPosFdbCalc_realize();
void FeedBackFilter_Init();
int32 LoadSpdCalc_realize();
uint8 Feedback_GetOnLoadFlag(void);
uint8 Feedback_GetMixErrOverFlag(void);
int64 Feedback_GetLoadToMotorCoef(void);
int64 Feedback_GetMotorToLoadCoef(void);


/**
 * @brief      初始化全闭环控制
 * @param[in]  cfg    配置参数
 */
void FeedBackOnLoad_Init(const FeedBackCfgTypedef* cfg)
{
	memset(&FeedBack.Static, 0, sizeof(FeedBackStaticTypedf));
	memset(&FeedBack.Eval, 0, sizeof(FeedBackEvalTypedf));

	FeedBack.pCfg = cfg;
	
	FeedBack.Static.MotorToLoadCoef = ((int64)(*FeedBack.pCfg->pLoadFeedPulse) << LOADCOEF) / FeedBack.pCfg->EncRes;
	if (FeedBack.Static.MotorToLoadCoef == 0)
	{
		FeedBack.Static.MotorToLoadCoef = 1 << LOADCOEF;
	}

	FeedBack.Static.LoadToMotorCoef = ((int64) FeedBack.pCfg->EncRes << MOTORCOEF) / (*FeedBack.pCfg->pLoadFeedPulse);
	if (FeedBack.Static.LoadToMotorCoef == 0)
	{
		FeedBack.Static.LoadToMotorCoef = 1 << MOTORCOEF;
	}
	
	FeedBackFilter_Init();
	
	FeedBackOnLoad_Update();
}


/**
 * @brief      初始化全闭环控制中的低通滤波器
 */
void FeedBackFilter_Init()
{
	FeedBack.Filter = PosLowPassFilt_Init(FeedBack.FilterMem, FeedBack.pCfg->LPFFreq, 
		FeedBack.pCfg->PosCtrlFreq * 10);
}


/**
 * @brief      复位全闭环控制
 */
void FeedBackOnLoad_Clr(void)
{
	memset(&FeedBack.Eval, 0, sizeof(FeedBackEvalTypedf));
	PosLowPassFilt_Clr(FeedBack.Filter);
}


/**
 * @brief      全闭环控制变量实时更新 1、更新反馈模式 FeedBack.Static.Mode 2、更新外部编码器的实时位置 FeedBack.Static.LoadActualAngle 3、更新外部编码器的反馈方向 FeedBack.Eval.FeedDir 4、更新内外环的切换标志位 FeedBack.Static.FeedBackSwitchFlag 5、更新混合控制偏差最大值 FeedBack.Static.MixErrMaxValue 6、更新混合偏差清0圈数 FeedBack.Static.MixErrClrRpm
 */
void FeedBackOnLoad_Update()
{
	int64 Temp = 0;
	
	// 内外环切换的处理
	if (FEEDBACKSWITCH == *FeedBack.pCfg->pMode)
	{
		// FeedBack.Static.FeedBackSwitchFlag
	}
	else
	{
		FeedBack.Static.FeedBackSwitchFlag = 0;
	}

	if ((FeedBack.Static.SwitchFlagLatch + FeedBack.Static.FeedBackSwitching) == 1)
	{
		FeedBack.Static.FeedBackSwitching = 1;
	}
	else
	{
		FeedBack.Static.FeedBackSwitching = 0;
	}

	FeedBack.Static.SwitchFlagLatch = FeedBack.Static.FeedBackSwitching;

	FeedBack.Static.OnLoadFlag = ((1 == FeedBack.Static.FeedBackSwitchFlag) || (FEEDBACKONLOAD == *FeedBack.pCfg->pMode)) ? 1 : 0;

	// 外环模式
	if (FEEDBACK_LOAD == FeedBack.Static.OnLoadFlag)
	{
		if (((FeedBack.pCfg->LPFFreq) * 2) >= FeedBack.pCfg->PosCtrlFreq * 10)
		{
			FeedBack.Eval.ActualAngle = FeedBack.Eval.LoadThetaFdb;
		}
		else
		{
			Temp = (int64) FeedBack.Eval.ActualAngleFdb * FeedBack.Static.MotorToLoadCoef + FeedBack.Eval.MotorToLoadCoefRem;
			FeedBack.Eval.ActualAngle = Temp >> LOADCOEF;
			FeedBack.Eval.MotorToLoadCoefRem = (int64) Temp - ((int64)FeedBack.Eval.ActualAngle << LOADCOEF);
		}		
	}
	// 内环模式
	else
	{
		FeedBack.Eval.ActualAngle = FeedBack.Eval.ActualAngleFdb;
		FeedBack.Static.LoadToMotorCoef = 1 << MOTORCOEF;
	}
}


/**
 * @brief      计算外环偏差
 * @param[in]  TargetRef    位置指令增量
 */
void LoadThetaErrCalc_realize(int32 TargetRef)
{
	FeedBack.Eval.LoadThetaErrLast = FeedBack.Eval.LoadThetaErr;
	FeedBack.Eval.LoadThetaErr = TargetRef - FeedBack.Eval.LoadThetaFdb + FeedBack.Eval.LoadThetaErrLast;
	
	FeedBack.Eval.MotorThetaErrLast = FeedBack.Eval.ActualAngle;
	FeedBack.Eval.MotorThetaErr = TargetRef - FeedBack.Eval.ActualAngle + FeedBack.Eval.MotorThetaErrLast;
}


/**
 * @brief      计算混合偏差，用于闭环
 * @param[in]  TargetAngle    位置指令
 * @return     混合偏差
 */
int32 LoadPosErrCalc_realize(int32 TargetAngle)
{
	int32 Temp = 0;

	FeedBack.Eval.MixThetaErr = FeedBack.Eval.LoadThetaErr - FeedBack.Eval.MotorThetaErr;

	// 混合偏差进行一阶低通处理
	Temp = PosLowPassFilt_realize(FeedBack.Filter, FeedBack.Eval.MixThetaErr) + FeedBack.Eval.MotorThetaErr;

	if (Temp == FeedBack.Eval.LoadThetaErr)
	{
		FeedBack.Eval.MotorThetaErr = 0;
	}

	return Temp;
}

/**
 * @brief      计算外环位置反馈增量
 * @return     外环速度
 */
int32 LoadPosFdbCalc_realize()
{
	if (FeedBack.Static.LoadPosFdbFirFlg == 0)  //上电第一次锁存外环位置反馈
	{
		FeedBack.Static.LoadPosFdbFirFlg = 1;

		FeedBack.Static.LoadActualAngleLast = *FeedBack.pCfg->pLoadActualAngle;
		FeedBack.Static.ActualAngleBase = *FeedBack.pCfg->pMotorActualAngle;
	}

	FeedBack.Eval.LoadThetaFdb = (*FeedBack.pCfg->pLoadActualAngle) - FeedBack.Static.LoadActualAngleLast;
	FeedBack.Static.LoadActualAngleLast = *FeedBack.pCfg->pLoadActualAngle;
	
	FeedBack.Eval.ActualAngleFdb = (*FeedBack.pCfg->pMotorActualAngle) - FeedBack.Static.ActualAngleBase;
	FeedBack.Static.ActualAngleBase = *FeedBack.pCfg->pMotorActualAngle;
	
	return LoadSpdCalc_realize();
}


/**
 * @brief      计算外环速度
 * @return     外环速度
 */
int32 LoadSpdCalc_realize()
{
	return (int32)(FeedBack.Eval.LoadThetaFdb * 60 * FeedBack.pCfg->PosCtrlFreq / FeedBack.pCfg->LoadEncRes);
}


/**
 * @brief      计算混合偏差，无论是否开启全闭环功能，都使用这个函数计算位置偏差
 * @return     位置偏差
 */
int32 PosErrCalc_realize()
{
	int32 ThetaErr = 0;

	switch (*FeedBack.pCfg->pMode)
	{
	case FEEDBACKONMOTOR:
		ThetaErr = (*FeedBack.pCfg->pTargetAngle) - (*FeedBack.pCfg->pMotorActualAngle);
		break;
	case FEEDBACKONLOAD:
		LoadThetaErrCalc_realize(*FeedBack.pCfg->pTargetRef);
		ThetaErr = LoadPosErrCalc_realize(*FeedBack.pCfg->pTargetAngle);
		break;
	case FEEDBACKSWITCH:
		if (0 == FeedBack.Static.FeedBackSwitching)
		{
			LoadThetaErrCalc_realize(*FeedBack.pCfg->pTargetRef);
		}
		else // 切换时要清除偏差
		{
			FeedBackOnLoad_Clr();
		}

		if (1 == FeedBack.Static.FeedBackSwitchFlag)
		{
			ThetaErr = LoadPosErrCalc_realize(*FeedBack.pCfg->pTargetAngle);
		}
		else
		{
			ThetaErr = FeedBack.Eval.MotorThetaErr;
		}
		break;
	default:
		ThetaErr = (*FeedBack.pCfg->pTargetAngle) - (*FeedBack.pCfg->pMotorActualAngle);
		break;
	}

	return ThetaErr;
}


/**
 * @brief      混合偏差监控，无论是否开启全闭环功能，都使用这个函数计算位置偏差 在MixErrClrRpm圈数内，DeltaSum超过MixErrMaxValue会报警；
 * @return     混合偏差，该值仅作为故障保护使用，不作为闭环。
 */
int32 FeedBackMixErrCheck()
{
	int32 InPosFdb = 0;
	int32 ExPosFdb = 0;

	static int32 CalCycNum = 0;   // 计算圈数
	static int32 CalCycPuls = 0;  // 计算圈数的脉冲累加值
	static int32 ActualAngleLast = 0;
	static int32 LoadActualAngleLast = 0;
	static int64 MotorFeedBackSum = 0; // 内环位置增量累计
	static int64 LoadFeedBackSum = 0;  // 外环位置增量累计
	static int64 DeltaSum = 0;

	/*
	将内外环的反馈计数清除：
	1、运行在内环时
	2、非使能时
	3、不需要偏差过大保护
	4、不需要清0混合偏差
	*/
	if ((*FeedBack.pCfg->pMixErrMaxValue == 0)
		|| (*FeedBack.pCfg->pMixErrClrRpm == 0)
		|| (FeedBack.Static.OnLoadFlag == FEEDBACK_MOTOR)
//		|| (cfg->mcStateRunFlag == 0)
		|| ((*FeedBack.pCfg->pPosLoopEnable) == 0))
	{
		MotorFeedBackSum = 0;
		LoadFeedBackSum = 0;

		DeltaSum = 0;
		
		ActualAngleLast = *FeedBack.pCfg->pMotorActualAngle;
		LoadActualAngleLast = *FeedBack.pCfg->pLoadActualAngle;
		
		FeedBack.Eval.MixErrOverFlag = 0;

		return (int32) DeltaSum;
	}

	InPosFdb = (*FeedBack.pCfg->pMotorActualAngle) - ActualAngleLast;
	ExPosFdb = (*FeedBack.pCfg->pLoadActualAngle) - LoadActualAngleLast;
	ActualAngleLast = *FeedBack.pCfg->pMotorActualAngle;
	LoadActualAngleLast = *FeedBack.pCfg->pLoadActualAngle;
		
	MotorFeedBackSum += InPosFdb;
	LoadFeedBackSum += ExPosFdb;
	CalCycPuls += InPosFdb;

	//若电机旋转一圈，圈数加一，重新计数
	if (ABS(CalCycPuls) >= FeedBack.pCfg->EncRes)
	{
		CalCycNum++;
		CalCycPuls = 0;
	}

	//在设定的圈数内，判断是否偏差过大
	if (CalCycNum < *FeedBack.pCfg->pMixErrClrRpm)
	{
		DeltaSum = ABS(LoadFeedBackSum - ((MotorFeedBackSum * FeedBack.Static.MotorToLoadCoef) >> LOADCOEF));
		//内外圈偏差过大或者方向相反长达500ms，报警
		if (DeltaSum > (int64) *FeedBack.pCfg->pMixErrMaxValue)
		{
			// 报出故障，后续添加
			FeedBack.Eval.MixErrOverFlag = 1;				
			LoadFeedBackSum = 0;
			MotorFeedBackSum = 0;
		}     		
	}
	else
	{
		LoadFeedBackSum = 0;
		MotorFeedBackSum = 0;
		DeltaSum = 0;
		CalCycNum = 0;
		FeedBack.Eval.MixErrOverFlag = 0;
	}
	
	// DeltaSum作为全闭环位置偏差显示在示波器上
	return (int32)DeltaSum;

}


/**
 * @brief      获取当前工作环路的标志位
 * @return     工作环路标志位：1:工作在外环  0:工作在内环。
 */
uint8 Feedback_GetOnLoadFlag(void)
{
	return FeedBack.Static.OnLoadFlag;
}


/**
 * @brief      获取混合偏差过大报警标志位
 * @return     混合偏差过大报警标志位
 */
uint8 Feedback_GetMixErrOverFlag(void)
{
	return FeedBack.Eval.MixErrOverFlag;
}

/**
 * @brief      获取外环向内环的转换系数 = (ENCRES << MOTORCOEF) / LOADFEEDPULSE
 * @return     外环向内环的转换系数
 */
int64 Feedback_GetLoadToMotorCoef(void)
{
	return FeedBack.Static.LoadToMotorCoef;
}

/**
 * @brief      获取内环向外环的转换系数 = (LOADFEEDPULSE << LOADCOEF) / ENCRES
 * @return     内环向外环的转换系数
 */
int64 Feedback_GetMotorToLoadCoef(void)
{
	return FeedBack.Static.MotorToLoadCoef;
}