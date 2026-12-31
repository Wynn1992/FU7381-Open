/*
 * Copyright (c) 2026-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : MIT.c
 * Author        : Gabriel
 * Date          : 2026-03-10
 * Description   : MIT 控制.
 *
 * Record        :
 * V1.0, 2026-03-10, Summer: Created file
 */


/********************************************************************************
 * Header Definition
 ********************************************************************************/
#include "MIT.h"


/********************************************************************************
 * Macro & Structure Definition
 *******************************************************************************/

#define MIT_Rank             (20)
#define MIT_Kp_Rank          (MIT_Rank - 7)
#define MIT_Kd_Rank          (MIT_Rank - 7)

#define MIT_LPF1_Freq         (1000)													  // 单位：0.1Hz
#define MIT_LPF2_Freq         (2000)                                                      // 单位：0.1Hz
#define MIT_LPF3_Freq         (2000)                                                      // 单位：0.1Hz


#define MIT_Kp                (*MIT.pCfg->pMKp)
#define MIT_Kd                (*MIT.pCfg->pMKd)


#define MIT_SpeedCmd          (*MIT.pCfg->pSpdCmd)     // MIT模式的速度指令给定 rpm  需上位机给定
#define MIT_SpdStep           (1)
#define MIT_CurrentCmd        (*MIT.pCfg->pCurCmd)
#define MIT_CurStep           (1)

#define MIT_Mode0_SwitchCur   (MIT.pCfg->CurCoe >> 3)   // 切换到模式0的电流 count

/* ------ 静态结构体用于固定值的变量，不清除 ------ */
typedef struct
{
	//	float Kp;      //kp kd是否清零待定
	//	float Kd;
} MITStaticTypedf;
/* ------ 动态结构体用于实时变化的变量，需要清除 ------ */
typedef struct
{
	int16 Torque_Ref;             // 最终电流指令输出
	int16 Torque_Ref_I;             // 最终电流指令输出
	int16 Torque_PosRef;        // 位置转化为电流指令输出值
	int16 Torque_SpdRef;        // 转矩转化为电流指令输出值
	int16 Torque_CurRef;	      // 速度转化为电流指令输出值

	int16 Torque_PosToCurComp;    //位置模式的电流补偿
	int16 Torque_SpdToCurComp;    //速度模式的电流补偿

	uint8 WorkMode;               //0：MIT空闲模式 1：电流模式 2：速度模式 3：位置模式
	uint8 WorkModeLatch;

	uint16 MITIdleMode_Count;

	int32 PosCmd;
	int32 SpdCmd;               //rpm
	int32 SpdCmd_Ref;           //
	int16 CurCmd;
	int32 CurCmd_Ref;           //
	uint16 Kp;
	uint16 Kd;

	int16 Torque_Act;		//力反馈，单位N
	int16 Torque_Act_I;		//力反馈转换成电流，单位cont
} MITDynamicTypedf;

typedef struct
{
	MITStaticTypedf Static;
	MITDynamicTypedf Dynamic;
	MITCfgTypedef* pCfg;
	LowPassFiltTypedef* Filter1;
	LowPassFiltTypedef* Filter2;
	LowPassFiltTypedef* Filter3;
	uint8 Filter1Mem[LPFILT_MEM_SIZE];
	uint8 Filter2Mem[LPFILT_MEM_SIZE];
	uint8 Filter3Mem[LPFILT_MEM_SIZE];
} MITTypedef;

MITTypedef MIT;

/********************************************************************************
 * Internal Routine Prototypes
 ********************************************************************************/
void MIT_Init(MITCfgTypedef* cfg);
void MIT_CmdParaUpdate(void);
void MIT_ModeUpdate(void);
void MIT_CurComp(void);
void MIT_Clr(void);
void MIT_Pos_realize(int32 ErrValue);   
int16 MIT_Spd_realize(void);   
int16 MIT_TrefCalc(void);

/**
 * @brief      参数初始化
 */
void MIT_Init(MITCfgTypedef* cfg)
{
	memset(&MIT, 0, sizeof(MITTypedef));
	
	MIT.pCfg = cfg;
	
	MIT.Filter1 = LowPassFilt_Init(MIT.Filter1Mem, (int32)MIT_LPF1_Freq, (int32)MIT.pCfg->CurCtrlFreq * 1000 * 10);
	MIT.Filter2 = LowPassFilt_Init(MIT.Filter2Mem, (int32)MIT_LPF2_Freq, (int32)MIT.pCfg->VelCtrlFreq * 1000 * 10);
	MIT.Filter3 = LowPassFilt_Init(MIT.Filter3Mem, (int32)MIT_LPF3_Freq, (int32)MIT.pCfg->PosCtrlFreq * 1000 * 10);
	
	MIT_CmdParaUpdate();
	MIT_ModeUpdate();
}


/**
 * @brief      MIT指令参数更新
 */
void MIT_CmdParaUpdate(void)
{
	if (*MIT.pCfg->pWorkMode == MITSERIAL)      
	{
		MIT.Dynamic.Kp = MIT_Kp;
		MIT.Dynamic.Kd = MIT_Kd;
//		MIT.Dynamic.PosCmd = MIT_PositionCmd;  //暂时不用
		if (*MIT.pCfg->pProfileFlag)
		{			
			if (MIT.Dynamic.WorkMode == MIT_MODE_VEL)
			{
				MIT.Dynamic.SpdCmd = MIT_SpeedCmd;
			}
			else if (MIT.Dynamic.WorkMode == MIT_MODE_CUR)
			{
				MIT.Dynamic.CurCmd = MIT_CurrentCmd;				
			}
		}
		else
		{
			MIT.Dynamic.CurCmd = 0;
			MIT.Dynamic.SpdCmd = 0;
		}
		
		
//        if (ABS(MIT.Dynamic.PosCmd - MIT_PositionCmd) <= MIT_PosStep)
//        {
//	        MIT.Dynamic.PosCmd = MIT_PositionCmd;
//        }
//		if (MIT.Dynamic.PosCmd < MIT_PositionCmd)          //位置指令斜坡
//		{
//			MIT.Dynamic.PosCmd += MIT_PosStep;
//		}
//		else if (MIT.Dynamic.PosCmd > MIT_PositionCmd)
//		{
//			MIT.Dynamic.PosCmd -= MIT_PosStep;
//		}
        //速度指令斜坡
		if (ABS(MIT.Dynamic.SpdCmd_Ref - MIT.Dynamic.SpdCmd) <= MIT_SpdStep)
		{
			MIT.Dynamic.SpdCmd_Ref = MIT.Dynamic.SpdCmd;
		}
		else if (MIT.Dynamic.SpdCmd_Ref < MIT.Dynamic.SpdCmd)          
		{
			MIT.Dynamic.SpdCmd_Ref += MIT_SpdStep;
		}
		else if (MIT.Dynamic.SpdCmd_Ref > MIT.Dynamic.SpdCmd)
		{
			MIT.Dynamic.SpdCmd_Ref -= MIT_SpdStep;
		}

		//电流指令斜坡
		if (ABS(MIT.Dynamic.CurCmd_Ref - MIT.Dynamic.CurCmd) <= MIT_CurStep)
		{
			MIT.Dynamic.CurCmd_Ref = MIT.Dynamic.CurCmd;
		}
		else if (MIT.Dynamic.CurCmd_Ref < MIT.Dynamic.CurCmd)          
		{
			MIT.Dynamic.CurCmd_Ref += MIT_CurStep;
		}
		else if (MIT.Dynamic.CurCmd_Ref > MIT.Dynamic.CurCmd)
		{
			MIT.Dynamic.CurCmd_Ref -= MIT_CurStep;
		}
	}
}

/**
 * @brief      MIT工作模式更新
 */
void MIT_ModeUpdate(void)
{
	if (*MIT.pCfg->pWorkMode == MITSERIAL)      
	{
		MIT.Dynamic.WorkModeLatch = MIT.Dynamic.WorkMode;
		if (MIT_Kp != 0)
		{
			MIT.Dynamic.WorkMode = MIT_MODE_POS;
			//进入位置模式复位
			if (MIT.Dynamic.WorkModeLatch != MIT.Dynamic.WorkMode && MIT.Dynamic.WorkModeLatch != MIT_MODE_OFF)
			{
				Reset_PosCmd();
			}
		}
		else if (MIT_Kp == 0 && MIT_Kd != 0)
		{
			MIT.Dynamic.WorkMode = MIT_MODE_VEL;
		}
		else if (MIT.Dynamic.Kp == 0 && MIT.Dynamic.Kd == 0 && MIT_CurrentCmd != 0)  //  用MIT_CurrentCmd，电流给0时会模式突变 && MIT.Dynamic.CurCmd != 0
		{
			MIT.Dynamic.WorkMode = MIT_MODE_CUR;
		}
		else
		{
			if (ABS(*MIT.pCfg->pActCur) <= MIT_Mode0_SwitchCur)
				MIT.Dynamic.MITIdleMode_Count++;

			if (MIT.Dynamic.MITIdleMode_Count > 1000)   //主循环执行计数，防止电流模式电流指令给0直接切换
				MIT.Dynamic.WorkMode = MIT_MODE_OFF;
		}
	}
}

/**
 * @brief      MIT位置/速度模式电流补偿
 */
void MIT_CurComp(void)
{
	if (*MIT.pCfg->pWorkMode == MITSERIAL)
	{
		if (MIT.Dynamic.WorkMode == MIT_MODE_POS)
		{

		}
	}
}

/**
 * @brief      动态参数和滤波器清零
 */
void MIT_Clr(void)
{
	memset(&MIT.Dynamic, 0, sizeof(MITDynamicTypedf));
	
	MIT.Filter1 = LowPassFilt_Init(MIT.Filter1Mem, (int32)MIT_LPF1_Freq, (int32)MIT.pCfg->CurCtrlFreq * 1000 * 10);
	MIT.Filter2 = LowPassFilt_Init(MIT.Filter2Mem, (int32)MIT_LPF2_Freq, (int32)MIT.pCfg->VelCtrlFreq * 1000 * 10);
	MIT.Filter3 = LowPassFilt_Init(MIT.Filter3Mem, (int32)MIT_LPF3_Freq, (int32)MIT.pCfg->PosCtrlFreq * 1000 * 10);
}

/**
 * @brief      位置环调度
 */
void MIT_Pos_realize(int32 ErrValue)
{
	int64 Torque_PosRef = 0;    // 位置转化为转矩指令输出值

	if (FEEDBACK_LOAD == Feedback_GetOnLoadFlag())
	{
		Torque_PosRef = ((int64)MIT.Dynamic.Kp * ErrValue * MIT.pCfg->CurCoe * Feedback_GetLoadToMotorCoef()) >> MOTORCOEF; 
	}
	else
		Torque_PosRef = (int64)MIT.Dynamic.Kp * ErrValue * MIT.pCfg->CurCoe;

	Torque_PosRef = (int64)((Torque_PosRef / MIT.pCfg->ForceConst) >> MIT_Kp_Rank);
	MIT.Dynamic.Torque_PosRef = (int16)MAX_MIN_LMT(Torque_PosRef, MIT.pCfg->CurLimMax, MIT.pCfg->CurLimMin);
	
	MIT.Dynamic.Torque_PosRef = (int16)LowPassFilt_realize(MIT.Filter3, MIT.Dynamic.Torque_PosRef);  
}

/**
 * @brief      速度环调度
 */
int16 MIT_Spd_realize(void)
{
	int32 TargetSpdRef = 0;     // 目标速度指令
	int32 ActualSpdFdb = 0;     // 实时速度反馈
	int64 Torque_SpdRef = 0;    // 速度转化为转矩指令输出值

	ActualSpdFdb = *MIT.pCfg->pActVel;
	

	if (MIT.Dynamic.WorkMode == MIT_MODE_POS)
	{
		TargetSpdRef = *MIT.pCfg->pTargetReftoSpd;
	}
	else if (MIT.Dynamic.WorkMode == MIT_MODE_VEL)
	{
		TargetSpdRef = MIT.Dynamic.SpdCmd_Ref;
	}

	TargetSpdRef = MAX_MIN_LMT(TargetSpdRef, MIT.pCfg->VelLimMax, MIT.pCfg->VelLimMin);
	
	Torque_SpdRef = (int64)(((int64)MIT.Dynamic.Kd * MIT.pCfg->CurCoe * (TargetSpdRef - ActualSpdFdb) / MIT.pCfg->ForceConst) >> MIT_Kd_Rank);

	MIT.Dynamic.Torque_SpdRef = (int16)MAX_MIN_LMT(Torque_SpdRef, MIT.pCfg->CurLimMax, MIT.pCfg->CurLimMin);

	MIT.Dynamic.Torque_SpdRef = (int16)LowPassFilt_realize(MIT.Filter2, MIT.Dynamic.Torque_SpdRef);

	// 这里必须更新速度指令
	return (int16)TargetSpdRef;
}

/**
 * @brief      电流环调度
 */
int16 MIT_TrefCalc(void)
{
	int16 Torque_Ref = 0;
	int16 IMAX = 0;
	int16 IMIN = 0;

	IMAX = MIT.pCfg->CurLimMax;
	IMIN = MIT.pCfg->CurLimMin;
	
	if (*MIT.pCfg->pWorkMode != MITSERIAL) return MIT.Dynamic.Torque_Ref;   

	switch (MIT.Dynamic.WorkMode)
	{
	case 1:
		MIT.Dynamic.Torque_PosRef = 0;
		MIT.Dynamic.Torque_SpdRef = 0;
		MIT.Dynamic.CurCmd_Ref = (int16)MAX_MIN_LMT(MIT.Dynamic.CurCmd_Ref, IMAX, IMIN);
		MIT.Dynamic.Torque_CurRef = MIT.Dynamic.CurCmd_Ref;
		break;
	case 2:
		MIT.Dynamic.Torque_PosRef = 0;
		//		MIT.Dynamic.Torque_CurRef = 0;                 //不允许进行直接电流前馈
		MIT.Dynamic.Torque_CurRef = MIT_CurrentCmd;    //允许进行直接电流前馈
		break;
	case 3:
		//		MIT.Dynamic.Torque_CurRef = 0;                 //不允许进行直接电流前馈
		MIT.Dynamic.Torque_CurRef = MIT_CurrentCmd;    //允许进行直接电流前馈
		break;
	default:
		MIT.Dynamic.Torque_PosRef = 0;
		MIT.Dynamic.Torque_SpdRef = 0;
		MIT.Dynamic.Torque_CurRef = 0;
		break;
	}
	
	Torque_Ref = MIT.Dynamic.Torque_PosRef + MIT.Dynamic.Torque_SpdRef + MIT.Dynamic.Torque_CurRef;
	MIT.Dynamic.Torque_Ref = (int16)MAX_MIN_LMT(Torque_Ref, IMAX, IMIN);
	
	return MIT.Dynamic.Torque_Ref;
}


/**
 * @brief      获取当前的MIT工作模式
 */
uint8 MIT_GetDynamicWorkMode(void)
{
	return MIT.Dynamic.WorkMode;
}
