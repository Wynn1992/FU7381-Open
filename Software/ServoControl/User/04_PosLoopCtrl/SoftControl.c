/*
 * Copyright (c) 2025-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : SoftControl.c
 * Author        : wynn.wang
 * Date          : 2025-04-20
 * Description   : 柔顺控制
 *
 * Record        :
 * V1.0, 2025-04-20, wynn.wang: Created file
 */


/********************************************************************************
 * Header Definition
 ********************************************************************************/
#include "SoftControl.h"


/********************************************************************************
 * Macro & Structure Definition
 *******************************************************************************/

#define Admittance_CrossOverFactor  (1)

#define Admittance_Rank             (20)
// 这里应该还有一个单位换算(m -> count)，但现在不知道齿轮比
#define Admittance_KP               (*mcFieldSoftControl.pCfg->pSKp)                       // K
#define Admittance_KI               (*mcFieldSoftControl.pCfg->pSKi)                       // B
#define Admittance_KD               (*mcFieldSoftControl.pCfg->pSKd)                       // M

#define Impedance_Rank              (20)
//#define Impedance_KP_Q20           (uint32)(0.0001f * ((uint32)1 << Impedance_Rank))           // K
//#define Impedance_KI_Q20           (uint32)(0.0001f * ((uint32)1 << Impedance_Rank))           // B
//#define Impedance_KD_Q20           (uint32)(0.0001f * ((uint32)1 << Impedance_Rank))           // M
#define Impedance_KP_Q20            (*mcFieldSoftControl.pCfg->pSKp)                       // K
#define Impedance_KI_Q20            (*mcFieldSoftControl.pCfg->pSKi)                       // B
#define Impedance_KD_Q20            (*mcFieldSoftControl.pCfg->pSKd)                       // M
#define Impedance_KI_TimCoe         (100.0)														// ms
#define Impedance_TVFR_Q12          _Q12(1.0)													// 转矩前馈的增益
#define Impedance_KP_Pos            (Impedance_KP_Q20 * 150)
#define Impedance_KP_Neg            Impedance_KP_Q20

#define Impedance_LPF_Freq1         (2000)														// 单位：0.1Hz
#define Impedance_LPF_Freq2         (2000)                                                      // 单位：0.1Hz
#define Impedance_LPF_Freq3         (1000)                                                      // 单位：0.1Hz

#define Impedance_Kp_Rank           (Impedance_Rank - 7)
#define Impedance_Ki_Rank           (Impedance_Rank - 7)
#define Impedance_Kd_Rank           (Impedance_Rank - 7)
#define Impedance_TVFR_Rank         (12)
#define Impedance_Tiff_Rank         (TOQFDFWDRS_RANK - 10)
#define Impedance_SpdDeadVal        (10)                                             // 速度的死区判断 单位：rpm
#define Impedance_IqComp            (I_Value(1.0f))
#define Impedance_VarIqSwVal        (10)                   // 电流切换阈值(额定电流的百分比)


/* ------ 静态结构体用于固定值的变量，不清除 ------ */
typedef struct
{
	uint16 TiffCoe;
	int16 SpdDead;
	int16 VarIqSwVal;
	int16 Impedance_Comp_Mod;
	int16 VelLmtPos;
	int16 VelLmtNeg;

	int64 Ts;
	int64 Ts_Square;
	int64 reftemp1;
	int64 reftemp2;
	int64 reftemp3;
	int64 item1;
	int64 item2;
	int64 item3;
	int64 torque_reftemp1;  // 刚度输出值
	int64 torque_reftemp2;
	int64 torque_reftemp3;

	float Ki_Coe;                  // Ki的系数
	float Kp;
	float Ki;
	float Kd;

} SoftCtrlStaticTypedf;

/* ------ 动态结构体用于实时变化的变量，需要清除 ------ */
typedef struct
{
	uint8 SwToPosFlag;
	uint8 SwToPosFlagLatch;
	uint8 SwToPosDoneFlag;        // 1：阻抗控制定位补偿 0：未补偿
	uint8 SwToPosIntegralFlag;    // 位置积分标志位

	int16 torque_ref;
	int16 torque_reftemp1;        // 刚度算法输出值
	int16 torque_reftemp2;        // 阻尼算法输出值
	int16 torque_reftemp3;	      // 惯性算法输出值
	int16 F_direct;               // 期望值接触力
	int16 F_envir;                // 实际值接触力
	int16 F_delta;                // 末端的期望力 - 末端的实际力
	int16 F_delta_last;
	int16 F_delta_last_last;

	int32 E;                      // E = Xc - Xd
	int32 E_last;
	int32 E_last_last;
	int32 pos_direct;             // Xd: 参考位置轨迹
	int32 pos_quantity;           // Xc: 发送给机器人的命令位置轨迹
	int32 pos_measure;            // Xm: 测量的位置轨迹
	int32 SpdFdbErr;
	int32 SpdFdbLatch;
	int32 Kp_Comp;
	int32 Kd_Comp;

	int64 Ki_Sum;                 // 位置积分的累计和

} SoftCtrlEvalTypedf;

/* -------------------------------------------------- */
typedef struct
{
	SoftCtrlStaticTypedf Static;
	SoftCtrlEvalTypedf Eval;
	LowPassFiltTypedef* Filter1;
	LowPassFiltTypedef* Filter2;
	LowPassFiltTypedef* Filter3;
	SoftCfgTypedef* pCfg;
	uint8 Filter1Mem[LPFILT_MEM_SIZE];
	uint8 Filter2Mem[LPFILT_MEM_SIZE];
	uint8 Filter3Mem[LPFILT_MEM_SIZE];
} SoftCtrlTypedef;


SoftCtrlTypedef mcFieldSoftControl = { 0 };

/********************************************************************************
 * Internal Routine Prototypes
 ********************************************************************************/
void FieldSoftControl_Init(SoftCfgTypedef* cfg);
void FieldSoftControl_PIDUpdate(void);
void FieldSoftControl_Clr(void);
int16 FieldSoftControl_realize(int32 thetaErr);
int16 FieldSoftControl_TiffCalc(void);
void FieldSoftControl_Update(void);
uint8 FieldSoftControl_GetSwToPosFlag(void);
uint8 FieldSoftControl_GetSwToPosDoneFlag(void);


/**
 * @brief      初始化柔顺控制
 * @param[in]  cfg    配置参数
 */
void FieldSoftControl_Init(SoftCfgTypedef* cfg)
{
	mcFieldSoftControl.pCfg = cfg;
	
	memset(&mcFieldSoftControl.Static, 0, sizeof(SoftCtrlStaticTypedf));
	memset(&mcFieldSoftControl.Eval, 0, sizeof(SoftCtrlEvalTypedf));
	
	mcFieldSoftControl.Filter1 = LowPassFilt_Init(mcFieldSoftControl.Filter1Mem, (int32) Impedance_LPF_Freq1, 
									(int32) mcFieldSoftControl.pCfg->PosCtrlFreq * 1000 * 10);
	
	mcFieldSoftControl.Filter2 = LowPassFilt_Init(mcFieldSoftControl.Filter2Mem, (int32) Impedance_LPF_Freq2, 
									(int32) mcFieldSoftControl.pCfg->CurCtrlFreq * 1000 * 10);
	
	mcFieldSoftControl.Filter3 = LowPassFilt_Init(mcFieldSoftControl.Filter3Mem, (int32) Impedance_LPF_Freq3, 
									(int32) mcFieldSoftControl.pCfg->CurCtrlFreq * 1000 * 10);
	
	FieldSoftControl_PIDUpdate();

	if (mcFieldSoftControl.pCfg->WorkMode == SC_LOCAL_IMPEDANCE)
	{
		mcFieldSoftControl.Static.TiffCoe = (uint16)Impedance_TVFR_Q12;
		mcFieldSoftControl.Static.SpdDead = ((int32) Impedance_SpdDeadVal << 14) / mcFieldSoftControl.pCfg->MotorMaxSpd;
		mcFieldSoftControl.Static.VarIqSwVal = (int16) mcFieldSoftControl.pCfg->RmsCurrent / Impedance_VarIqSwVal;
		mcFieldSoftControl.Static.Ki_Coe = 1000.0f / mcFieldSoftControl.pCfg->PosCtrlFreq / Impedance_KI_TimCoe;
	}
	else if (mcFieldSoftControl.pCfg->WorkMode == SC_LOCAL_ADMITTANCE)
	{
//		mcFieldSoftControl.Static.Ts = (int64)(1 << Admittance_Rank) / POSCTRL_FREQUENCY; // 放大1000倍   262,144
//		mcFieldSoftControl.Static.Ts_Square = (int64)(1 << Admittance_Rank) / POSCTRL_FREQUENCY / POSCTRL_FREQUENCY; // 放大1000000倍   65,536
//		// 数据格式：Q20 * 10^6
//		mcFieldSoftControl.Static.item1 = (int64)(mcFieldSoftControl.Static.Kp * 1000000) << (2 + Admittance_Rank); // 4Md   419,430,400
//		mcFieldSoftControl.Static.item2 = (int64)(mcFieldSoftControl.Static.Ki * mcFieldSoftControl.Static.Ts * 1000 * 2); // 2Bd * Ts   52,428.8
//		mcFieldSoftControl.Static.item3 = (int64)(mcFieldSoftControl.Static.Kd * mcFieldSoftControl.Static.Ts_Square); // Kd * Ts^2    6.5536
		mcFieldSoftControl.Static.Ts = (int64)(1 << Admittance_Rank) / mcFieldSoftControl.pCfg->PosCtrlFreq; // 放大1000倍   262,144
		mcFieldSoftControl.Static.Ts_Square = (int64)(1 << Admittance_Rank) / mcFieldSoftControl.pCfg->PosCtrlFreq  \
			/ mcFieldSoftControl.pCfg->PosCtrlFreq; // 放大1000000倍   65,536
		// 数据格式：Q20 * 10^6
		mcFieldSoftControl.Static.item1 = (int64)(mcFieldSoftControl.Static.Kp * 1000000) << 2; // 4Md   419,430,400
		mcFieldSoftControl.Static.item2 = (int64)(mcFieldSoftControl.Static.Ki * 1000 * 2 
			/ mcFieldSoftControl.pCfg->PosCtrlFreq); // 2Bd * Ts   52,428.8
		mcFieldSoftControl.Static.item3 = (int64)(mcFieldSoftControl.Static.Kd / mcFieldSoftControl.pCfg->PosCtrlFreq  \
			/ mcFieldSoftControl.pCfg->PosCtrlFreq); // Kd * Ts^2    6.5536

		
		mcFieldSoftControl.Static.VelLmtPos = ABS(mcFieldSoftControl.pCfg->VelLmt);
		mcFieldSoftControl.Static.VelLmtNeg = 0 - mcFieldSoftControl.Static.VelLmtPos;
	}	
}

/**
 * @brief      更新柔顺控制的PID增益
 */
void FieldSoftControl_PIDUpdate(void)
{
	if (mcFieldSoftControl.pCfg->WorkMode == SC_LOCAL_IMPEDANCE)
	{
		mcFieldSoftControl.Static.Kp = Impedance_KP_Q20 + mcFieldSoftControl.Eval.Kp_Comp;
		mcFieldSoftControl.Static.Kd = Impedance_KD_Q20 + mcFieldSoftControl.Eval.Kd_Comp;
		mcFieldSoftControl.Static.Impedance_Comp_Mod = *mcFieldSoftControl.pCfg->pCompMode;
	}
	else if (mcFieldSoftControl.pCfg->WorkMode == SC_LOCAL_ADMITTANCE)
	{
		mcFieldSoftControl.Static.Kp = Admittance_KP;
		mcFieldSoftControl.Static.Ki = Admittance_KI;
		mcFieldSoftControl.Static.Kd = Admittance_KD;		
	}	
}


/**
 * @brief      实时更新柔顺控制的相关变量
 */
void FieldSoftControl_Update(void)
{
	int16 F_envir = 0;
	
	if (mcFieldSoftControl.pCfg->WorkMode == SC_LOCAL_ADMITTANCE)
	{
		mcFieldSoftControl.Eval.pos_direct = *mcFieldSoftControl.pCfg->pSXPosCmd; // 机械臂末端位置期望值
		mcFieldSoftControl.Eval.pos_measure = *mcFieldSoftControl.pCfg->pSXPosAct; // 机械臂末端位置实际值
		mcFieldSoftControl.Eval.F_direct = Sign_NP(*mcFieldSoftControl.pCfg->pTargetRef) 
			* (*mcFieldSoftControl.pCfg->pSXForceCmd); // 期望值接触力		
		F_envir = *mcFieldSoftControl.pCfg->pSXForceAct; //(int16)usSRegInBuf[ACTCUR];
		
		if (ABS(F_envir) > ABS(mcFieldSoftControl.Eval.F_direct))
		{
			mcFieldSoftControl.Eval.F_envir = F_envir; // 实际值接触力
		}
		else
		{
			mcFieldSoftControl.Eval.F_envir = mcFieldSoftControl.Eval.F_direct;
		}		
	}	
}

/**
 * @brief      复位柔顺控制
 */
void FieldSoftControl_Clr(void)
{
	memset(&mcFieldSoftControl.Eval, 0, sizeof(SoftCtrlEvalTypedf));
	LowPassFilt_Clr(mcFieldSoftControl.Filter1);
	LowPassFilt_Clr(mcFieldSoftControl.Filter2);
	LowPassFilt_Clr(mcFieldSoftControl.Filter3);
}


/**
 * @brief      实现柔顺控制，更新速度指令
 * @param[in]  thetaErr    位置偏差
 * @return     速度指令
 */
int16 FieldSoftControl_realize(int32 thetaErr)
{	
	int16 torque_reftemp = 0;
	int16 cmdvel = 0;
	int32 TargetSpdRef = 0;     // 目标速度指令
	int32 ActualSpdFdb = 0;     // 实时速度反馈
	int64 torque_reftemp1 = 0;  // 刚度输出值
	int64 torque_reftemp2 = 0;
	int64 torque_reftemp3 = 0;  // 阻尼输出值
	int64 IMAX = 0;
	int64 IMIN = 0;

	if (mcFieldSoftControl.pCfg->WorkMode == SC_LOCAL_IMPEDANCE)
	{
		IMAX = (int64) mcFieldSoftControl.pCfg->CurLimMax;
		IMIN = (int64) mcFieldSoftControl.pCfg->CurLimMin;

		torque_reftemp1 = (int64)mcFieldSoftControl.Static.Kp * thetaErr * (int16) mcFieldSoftControl.pCfg->CurCoe;
		torque_reftemp1 = (int64)((torque_reftemp1 / (int16) mcFieldSoftControl.pCfg->ForceConst) >> Impedance_Kp_Rank);

		if (mcFieldSoftControl.Eval.SwToPosIntegralFlag == 1)
		{
			mcFieldSoftControl.Eval.Ki_Sum += mcFieldSoftControl.Static.Ki_Coe * torque_reftemp1;
		}
		else if (mcFieldSoftControl.Eval.SwToPosIntegralFlag == 0)
		{
			mcFieldSoftControl.Eval.Ki_Sum = 0;
		}

		torque_reftemp1 += mcFieldSoftControl.Eval.Ki_Sum;
		mcFieldSoftControl.Eval.torque_reftemp1 = (int16)MAX_MIN_LMT(torque_reftemp1, IMAX, IMIN);

		ActualSpdFdb = *mcFieldSoftControl.pCfg->pActVel;
		TargetSpdRef = *mcFieldSoftControl.pCfg->pTargetReftoSpd;
		torque_reftemp = MAX_MIN_LMT(TargetSpdRef, mcFieldSoftControl.pCfg->VelLimMax, 
			mcFieldSoftControl.pCfg->VelLimMin);
		torque_reftemp3 = (int64)(((int64)mcFieldSoftControl.Static.Kd * mcFieldSoftControl.pCfg->CurCoe 
			* (TargetSpdRef - ActualSpdFdb) / (int16) mcFieldSoftControl.pCfg->ForceConst) >> Impedance_Kd_Rank);
		torque_reftemp = (int16)MAX_MIN_LMT(torque_reftemp3, IMAX, IMIN);

		mcFieldSoftControl.Eval.torque_reftemp3 = LowPassFilt_realize(mcFieldSoftControl.Filter1, torque_reftemp);

		// 这里必须更新速度指令
		cmdvel = TargetSpdRef;
	}
	else if (mcFieldSoftControl.pCfg->WorkMode == SC_LOCAL_ADMITTANCE)
	{
		FieldSoftControl_Update();

		// 计算力跟踪误差，并锁存
		mcFieldSoftControl.Eval.F_delta_last_last = mcFieldSoftControl.Eval.F_delta_last;
		mcFieldSoftControl.Eval.F_delta_last = mcFieldSoftControl.Eval.F_delta;
		mcFieldSoftControl.Eval.F_delta = mcFieldSoftControl.Eval.F_direct - mcFieldSoftControl.Eval.F_envir;  
		
		mcFieldSoftControl.Eval.E_last = mcFieldSoftControl.Eval.E;
		mcFieldSoftControl.Eval.E_last_last = mcFieldSoftControl.Eval.E_last;
		
		mcFieldSoftControl.Static.reftemp1 = mcFieldSoftControl.Static.item1 + mcFieldSoftControl.Static.item2 
			+ mcFieldSoftControl.Static.item3;  // w1 = 4 * Md + 2 * Bd * Ts + Kd * Ts^2
		mcFieldSoftControl.Static.reftemp2 = 0 - 2 * mcFieldSoftControl.Static.item1 
			+ 2 * mcFieldSoftControl.Static.item3;  // w2 = -8 * Md + 2 * Kd * Ts^2
		mcFieldSoftControl.Static.reftemp3 = mcFieldSoftControl.Static.item1 - mcFieldSoftControl.Static.item2 
			+ mcFieldSoftControl.Static.item3;  // w3 = 4 * Md - 2 * Bd * Ts + Kd * Ts^2

		torque_reftemp1 = mcFieldSoftControl.Static.Ts_Square * ((int64)mcFieldSoftControl.Eval.F_delta 
			+ 2 * (int64)mcFieldSoftControl.Eval.F_delta_last + (int64)mcFieldSoftControl.Eval.F_delta_last_last);
		//单位转换：A --> N，这里的单位转换可能需要更改
		torque_reftemp1 = torque_reftemp1 * (int16) mcFieldSoftControl.pCfg->ForceConst 
			/ mcFieldSoftControl.pCfg->CurCoe; 
		
		torque_reftemp2 = mcFieldSoftControl.Static.reftemp2 * mcFieldSoftControl.Eval.E_last;
		torque_reftemp3 = mcFieldSoftControl.Static.reftemp3 * mcFieldSoftControl.Eval.E_last_last;
		
//		mcFieldSoftControl.Static.torque_reftemp1 = torque_reftemp1;
//		mcFieldSoftControl.Static.torque_reftemp2 = torque_reftemp2;
//		mcFieldSoftControl.Static.torque_reftemp3 = torque_reftemp3;
		
		mcFieldSoftControl.Eval.E = (int32)((torque_reftemp1 - torque_reftemp2 - torque_reftemp3) 
			/ mcFieldSoftControl.Static.reftemp1);		
//		pos_quantity = mcFieldSoftControl.Eval.pos_direct + mcFieldSoftControl.Eval.E;
		// 逆运动学计算
		mcFieldSoftControl.Eval.pos_quantity = mcFieldSoftControl.Eval.E;
		
		cmdvel = PI_Pos_realize(thetaErr + mcFieldSoftControl.Eval.pos_quantity) 
			+ (*mcFieldSoftControl.pCfg->pSpdFF);
		
//		if (Sign_NP(mcFocCtrl.TargetRef) >= 0)
//		{
//			cmdvel = MAXLMT(cmdvel, mcFieldSoftControl.Static.VelLmtPos);
//		}
//		else
//		{
//			cmdvel = MINLMT(cmdvel, mcFieldSoftControl.Static.VelLmtNeg);
//		}
//		
//		cmdvel = MAX_MIN_LMT(cmdvel, mcFieldSoftControl.Static.VelLmtPos, mcFieldSoftControl.Static.VelLmtNeg);
	}	
	
	return cmdvel;
}


/**
 * @brief      阻抗控制的消除定位误差控制补偿，电流环调度
 * @return     电流指令
 */
int16 FieldSoftControl_TiffCalc(void)
{
	int16 torque_tiff = 0;
	int16 torque_reftemp = 0;
	int16 SpdFdb = 0;
	int16 IqFdb = 0;
	int16 cmdcur = 0;
		
	if (mcFieldSoftControl.pCfg->WorkMode != SC_LOCAL_IMPEDANCE)  return cmdcur;
	

	IqFdb = *mcFieldSoftControl.pCfg->pActCur;
	SpdFdb = *mcFieldSoftControl.pCfg->pActVel; // (int16)NFOC_SFOUT;
	
	switch (mcFieldSoftControl.Static.Impedance_Comp_Mod)
	{
		case 0:
			mcFieldSoftControl.Eval.Kp_Comp = 0;
			mcFieldSoftControl.Eval.SwToPosDoneFlag = 0;
			mcFieldSoftControl.Eval.SwToPosIntegralFlag = 0;
			break;
		case 1:
			// 变阻抗控制，位置偏差越大，阻抗增益越大
			mcFieldSoftControl.Eval.SwToPosDoneFlag = 0;
			mcFieldSoftControl.Eval.SwToPosIntegralFlag = 0;
			
			if ((ABS(*mcFieldSoftControl.pCfg->pThetaErr) > mcFieldSoftControl.pCfg->PeinPosRange)
				&& (ABS(SpdFdb) <= mcFieldSoftControl.Static.SpdDead)
				&& (ABS(IqFdb) <= mcFieldSoftControl.Static.VarIqSwVal))
			{
				mcFieldSoftControl.Eval.Kp_Comp += (int32)Impedance_KP_Q20 * ABS(*mcFieldSoftControl.pCfg->pThetaErr) 
					/ mcFieldSoftControl.pCfg->PeinPosRange;
				mcFieldSoftControl.Eval.Kp_Comp = (int32)MAX_MIN_LMT(mcFieldSoftControl.Eval.Kp_Comp, Impedance_KP_Pos, 
					Impedance_KP_Neg);
			}
			else if ((ABS(SpdFdb) <= mcFieldSoftControl.Static.SpdDead)
				&& (ABS(IqFdb) <= mcFieldSoftControl.Static.VarIqSwVal))
			{
				
			}
			else
			{
				mcFieldSoftControl.Eval.Kp_Comp = 0;
			}
			
			break;
		case 2:
			// 静止时，引入速度环作闭环控制
			mcFieldSoftControl.Eval.Kp_Comp = 0;
			mcFieldSoftControl.Eval.SwToPosIntegralFlag = 0;
			
			if ((ABS(*mcFieldSoftControl.pCfg->pThetaErr) > mcFieldSoftControl.pCfg->PeinPosRange)
				&& (ABS(SpdFdb) <= mcFieldSoftControl.Static.SpdDead)
				&& (ABS(IqFdb) <= mcFieldSoftControl.Static.VarIqSwVal))
			{
				mcFieldSoftControl.Eval.SwToPosFlag = 1;
			}
			else
			{
				mcFieldSoftControl.Eval.SwToPosFlag = 0;
			}

			if ((!mcFieldSoftControl.Eval.SwToPosFlag) && (mcFieldSoftControl.Eval.SwToPosFlagLatch))
			{
				clr_csr(DRV1_FCR1, WPILDEN);	// NFOC_WUFIN不自动装载进NFOC_FIX0

				clr_csr(DRV1_FCR1, WPIAUTO1);   // 每个systick自动计算一次外环
				clr_csr(DRV1_FCR1, WPIAUTO0);   // 每个载波自动计算一次外环

				clr_csr(DRV1_FCR3, IQRF_SEL);   // 0-电流环计算; 1-速度环计算
				mcFieldSoftControl.Eval.SwToPosDoneFlag = 0;
			}
			else if ((!mcFieldSoftControl.Eval.SwToPosFlagLatch) && (mcFieldSoftControl.Eval.SwToPosFlag))
			{
				set_csr(DRV1_FCR1, WPILDEN);    // NFOC_WUFIN自动装载进NFOC_FIX0

				set_csr(DRV1_FCR1, WPIAUTO1);   // 每个systick自动计算一次外环
				set_csr(DRV1_FCR1, WPIAUTO0);   // 每个载波自动计算一次外环

				set_csr(DRV1_FCR3, IQRF_SEL);   // 0-电流环计算; 1-速度环计算
				mcFieldSoftControl.Eval.SwToPosDoneFlag = 1;
			}

			mcFieldSoftControl.Eval.SwToPosFlagLatch = mcFieldSoftControl.Eval.SwToPosFlag;
			break;
		case 3:
			// 静止时，位置环引入积分控制
			mcFieldSoftControl.Eval.Kp_Comp = 0;
			mcFieldSoftControl.Eval.SwToPosDoneFlag = 0;
			
			if ((ABS(*mcFieldSoftControl.pCfg->pThetaErr) > mcFieldSoftControl.pCfg->PeinPosRange)
				&& (ABS(SpdFdb) <= mcFieldSoftControl.Static.SpdDead)
				&& (ABS(IqFdb) <= mcFieldSoftControl.Static.VarIqSwVal))
			{
				mcFieldSoftControl.Eval.SwToPosIntegralFlag = 1;
			}
			else if ((ABS(SpdFdb) <= mcFieldSoftControl.Static.SpdDead)
				&& (ABS(IqFdb) <= mcFieldSoftControl.Static.VarIqSwVal))
			{
				mcFieldSoftControl.Eval.SwToPosIntegralFlag = 2;
			}
			else
			{
				mcFieldSoftControl.Eval.SwToPosIntegralFlag = 0;
			}
			
			break;
		default:
			break;
	}	
	
	torque_tiff = (int16)(((int64)ToqFF_GetSpdToCurCoef() * (ToqFdFwd.SpdRefErr - mcFieldSoftControl.Eval.SpdFdbErr)) >> Impedance_Tiff_Rank);
//	torque_tiff = (int16)(((int64)ToqFF_GetSpdToCurCoef() * (ToqFdFwd.SpdRefErr)) >> Impedance_Tiff_Rank);
	torque_tiff = (int16)MAX_MIN_LMT(torque_tiff, mcFieldSoftControl.pCfg->CurLimMax, mcFieldSoftControl.pCfg->CurLimMin);		
	torque_tiff = (int16)(((int32)torque_tiff * mcFieldSoftControl.Static.TiffCoe) >> Impedance_TVFR_Rank);
	
	mcFieldSoftControl.Eval.torque_reftemp2 = (int16)LowPassFilt_realize(mcFieldSoftControl.Filter2, torque_tiff);
	
	torque_reftemp = mcFieldSoftControl.Eval.torque_reftemp1 + \
			    	 mcFieldSoftControl.Eval.torque_reftemp2 + \
		             mcFieldSoftControl.Eval.torque_reftemp3;

	mcFieldSoftControl.Eval.torque_ref = (int16)MAX_MIN_LMT(torque_reftemp, mcFieldSoftControl.pCfg->CurLimMax, \
		mcFieldSoftControl.pCfg->CurLimMin);
	
	if (mcFieldSoftControl.Eval.SwToPosDoneFlag == 0)
	{
		cmdcur = mcFieldSoftControl.Eval.torque_ref;
	}
	return cmdcur;
}


/**
 * @brief      更新速度反馈增量
 */
void FieldSoftControl_AccActCalc(void)
{
	int16 SpdFdb = *mcFieldSoftControl.pCfg->pActVel; // (int16)NFOC_SFOUT;

	mcFieldSoftControl.Eval.SpdFdbErr = (SpdFdb - mcFieldSoftControl.Eval.SpdFdbLatch) 
		/ ((uint16) mcFieldSoftControl.pCfg->VelCtrlFreq / (uint16) mcFieldSoftControl.pCfg->PosCtrlFreq);

	mcFieldSoftControl.Eval.SpdFdbLatch = SpdFdb;
}

/**
 * @brief      判断当前是否电机已停止运动但位置误差偏大，若是则开启定位补偿
 * @return     电机停止运动的标志位
 */
uint8 FieldSoftControl_GetSwToPosFlag(void)
{
	return mcFieldSoftControl.Eval.SwToPosFlag;
}

/**
 * @brief      获取阻抗控制定位补偿标志位
 * @return     阻抗控制定位补偿标志位
 */
uint8 FieldSoftControl_GetSwToPosDoneFlag(void)
{
	return mcFieldSoftControl.Eval.SwToPosDoneFlag;
}