/*
 * Copyright (c) 2024-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : ForceCtrl.c
 * Author        : Victor.jin
 * Date          : 2024-01-18
 * Description   : 力控
 *
 * Record        :
 * V1.0, 2024-01-18, Victor.jin: Created file
 */


/********************************************************************************
 * Header Definition
 ********************************************************************************/
#include <Myproject.h>

#if FUNC_FORCECTRL_ENABLED
/********************************************************************************
 * Macro & Structure Definition
 *******************************************************************************/
ForceCtrlPTypedef ForceCtrl;



/********************************************************************************
 * Internal Routine Prototypes
 ********************************************************************************/
void ForceCtrl_Init(void);
void ForceCtrl_Clr(void);
void ForceCtrl_Update(void);
void ForceCtrl_RunInit(void);
void ForceCtrl_PosFastFall_Process(void);
void ForceCtrl_SpdSlowFall_Process(void);
void ForceCtrl_ToqHolding_Process(void);
void ForceCtrl_SpdSlow_Process(void);
void ForceCtrl_PosFast_Process(void);
void ForceCtrl_Rollback_Process(void);
void ForceCtrl_ResetSensor(void);


/**
 * @brief      力控模式初始化
 */
void ForceCtrl_Init(void)
{
	memset(&ForceCtrl, 0, sizeof(ForceCtrlPTypedef));
	ForceCtrl.Status = FC_POS_FAST_FALL;
	ForceCtrl.TimeCounter = 0;
	ForceCtrl.TimeCounter_EN = 0;
}


/**
 * @brief      力控模式
 */
void ForceCtrl_Clr(void)
{
	ForceCtrl.Status = FC_POS_FAST_FALL;
	ForceCtrl.PauseFlag = 0;
	ForceCtrl.RollbackFlag = 0;
}


/**
 * @brief      力控模式切换, 主循环函数调用
 */
void ForceCtrl_Update(void)
{
	if (usSRegHoldBuf[FCMOD]) // 0-不开启该功能	1-开环力控单次模式	2-开环力控循环模式	3-闭环力控单次模式	4-闭环力控循环模式
	{
		ForceCtrl.CtrlModePre = usSRegHoldBuf[FCMOD]; // 若开启力控功能则记录下此次模式

		usSRegHoldBuf[OPMODESWITCH] = 4; // P-S-T模式

		if (ForceCtrl.PauseFlag == 1)
		{
			return;
		}

		// 第一段 P 高速下探至安全位置
		if (FC_POS_FAST_FALL == ForceCtrl.Status)
		{
			ForceCtrl_PosFastFall_Process();
		}
		// 第二段 S 低速运行至工件接触面
		else if (FC_SPD_SLOW_FALL == ForceCtrl.Status)
		{
			ForceCtrl_SpdSlowFall_Process();
		}
		// 第三段 T 在接触面逐渐加压至目标压力然后保压
		else if (FC_TOQ_HOLDING == ForceCtrl.Status)
		{
			ForceCtrl_ToqHolding_Process();
		}
		// 第四段 S 低速离开工件接触面到达安全位置
		else if (FC_SPD_SLOW_RISE == ForceCtrl.Status)
		{
			ForceCtrl_SpdSlow_Process();
		}
		// 第五段 P 从安全位置回到工艺初始位置
		else if (FC_POS_FAST_RISE == ForceCtrl.Status)
		{
			ForceCtrl_PosFast_Process();
		}
	}
	else	// 0-关闭力控功能
	{
		if (ForceCtrl.CtrlModePre) // 刚关闭力控功能的这一拍会关闭模式切换选择，后面可以自行打开模式切换选择开关
		{
			usSRegHoldBuf[OPMODESWITCH] = 0; // 关闭模式切换选择功能

			ForceCtrl.CtrlModePre = usSRegHoldBuf[FCMOD];
		}
	}
}

/**
 * @brief      故障保护回退安全位置
 */
void ForceCtrl_Rollback_Process(void)
{
	int32 FcSafePos = 0;

	if (ForceCtrl.RollbackFlag == 1) return;

	// 第一段 P 高速下探至安全位置
	if (FC_POS_FAST_FALL == ForceCtrl.Status)
	{
		if (((usSRegHoldBuf[FCMOD] == FCMODE_OPENLOOP_ONCE) || (usSRegHoldBuf[FCMOD] == FCMODE_OPENLOOP_REPEAT))	// 开环力控
			&& (Position_Profile_GetMotionStatus() == MS_FINISH) && (mcFocCtrl.TargetRef == 0)
			&& (ABS(mcFocCtrl.ThetaErr) > (int16)usSRegHoldBuf[FCPEVALUE])
			&& (ABS((int16)usSRegInBuf[ACTVEL]) <= (int16)usSRegHoldBuf[FCSLOWSPD] * 0.2f)
			&& ((int16)usSRegHoldBuf[FCPEVALUE] != 0))
		{
			Motor_SerialIn_StartSuspend();	// 暂停
			ForceCtrl.Status = FC_POS_FAST_RISE;
			Motor_Profile_Reset(); // 切换到位置模式前对齐位置

			ForceCtrl.RollbackFlag = 2;
			ForceCtrl.TimeCounter_EN = 0;
		}
		else if (((usSRegHoldBuf[FCMOD] == FCMODE_CLOSEDLOOP_ONCE) || (usSRegHoldBuf[FCMOD] == FCMODE_CLOSEDLOOP_REPEAT))	// 闭环力控
			&& (Position_Profile_GetMotionStatus() == MS_FINISH) && (mcFocCtrl.TargetRef == 0)
			&& (ABS(mcFocCtrl.ThetaErr) > (int16)usSRegHoldBuf[FCPEVALUE])
			&& (ABS((int16)usSRegInBuf[ACTVEL]) <= (int16)usSRegHoldBuf[FCSLOWSPD] * 0.2f)
			&& ((int16)usSRegHoldBuf[FCPEVALUE] != 0))
		{
			Motor_SerialIn_StartSuspend();	// 暂停
			ForceCtrl.Status = FC_POS_FAST_RISE;
			Motor_Profile_Reset(); // 切换到位置模式前对齐位置

			ForceCtrl.RollbackFlag = 2;
			ForceCtrl.TimeCounter_EN = 0;
		}
	}
	// 第二段 S 低速运行至工件接触面
	else if (FC_SPD_SLOW_FALL == ForceCtrl.Status)
	{
		FcSafePos = ((int32)(usSRegHoldBuf[FCSAFPOS_H] << 16) | usSRegHoldBuf[FCSAFPOS_L]);
		FcSafePos += (int64)mcFocCtrl.EncRes * 5 *1000 / (((int32)usSRegHoldBuf[PITCH_H] << 16) | (uint16)usSRegHoldBuf[PITCH_L]);

		if (((usSRegHoldBuf[FCMOD] == FCMODE_CLOSEDLOOP_ONCE) || (usSRegHoldBuf[FCMOD] == FCMODE_CLOSEDLOOP_REPEAT)))	// 闭环力控
		{
			if ((mcFocCtrl.ActualAngle >= FcSafePos)
				&& (ABS((int16)usSRegInBuf[ACTVEL]) >= ((int16)usSRegHoldBuf[FCSLOWSPD] * 0.8f))
				&& ((int16)usSRegInBuf[ACTFRC] < ((int16)usSRegHoldBuf[FCTHRESHOLD] * 0.5f)))
			{
				Motor_SerialIn_StartSuspend();	// 暂停
				ForceCtrl.Status = FC_POS_FAST_RISE;
				Motor_Profile_Reset(); // 切换到位置模式前对齐位置

				ModeSW.SwitchFlag = 1;
				ForceCtrl.RollbackFlag = 1;
				ForceCtrl.TimeCounter_EN = 0;
			}
		}
	}
	// 第三段 T 在接触面逐渐加压至目标压力然后保压
	else if (FC_TOQ_HOLDING == ForceCtrl.Status)
	{
		if (((usSRegHoldBuf[FCMOD] == FCMODE_OPENLOOP_ONCE) || (usSRegHoldBuf[FCMOD] == FCMODE_OPENLOOP_REPEAT))	// 开环力控
			&& (ABS((int16)NFOC_IQ) >= ABS((int16)usSRegHoldBuf[FCERRVALUE]))
			&& ((int16)usSRegHoldBuf[FCERRVALUE] != 0))
		{
			Motor_SerialIn_StartSuspend();	// 暂停
			ForceCtrl.Status = FC_POS_FAST_RISE;
			Motor_Profile_Reset(); // 切换到位置模式前对齐位置

			ForceCtrl.RollbackFlag = 1;
			ForceCtrl.TimeCounter_EN = 0;
			PI_Spd_Clear();
			PI_Toq_Clear();
		}
		else if (((usSRegHoldBuf[FCMOD] == FCMODE_CLOSEDLOOP_ONCE) || (usSRegHoldBuf[FCMOD] == FCMODE_CLOSEDLOOP_REPEAT))	// 闭环力控
			&& (ForceCtrl.FrcFdb >= (int16)usSRegHoldBuf[FCERRVALUE])
			&& ((int16)usSRegHoldBuf[FCERRVALUE] != 0))
		{
			Motor_SerialIn_StartSuspend();	// 暂停
			ForceCtrl.Status = FC_POS_FAST_RISE;
			Motor_Profile_Reset(); // 切换到位置模式前对齐位置

			ForceCtrl.RollbackFlag = 1;
			ForceCtrl.TimeCounter_EN = 0;
			PI_Spd_Clear();
			PI_Toq_Clear();
		}
	}
	else if (FC_POS_FAST_RISE == ForceCtrl.Status)
	{
		if (ForceCtrl.RollbackFlag == 2)
		{
			ModeSW.SwitchFlag = 1;
			ForceCtrl.RollbackFlag = 1;
		}
	}
}

/**
 * @brief      第一段 P 高速下探至安全位置
 */
void ForceCtrl_PosFastFall_Process(void)
{
	// 切换当前模式为位置模式
	SetReg(usSRegInBuf[DIGINSTATUS], INSTATUS_OPMODECHANGE1, INSTATUS_OPMODECHANGE1);

	// 当前目标位置设为安全位置
	ForceCtrl.MoveDis_H = usSRegHoldBuf[FCSAFPOS_H];
	ForceCtrl.MoveDis_L = usSRegHoldBuf[FCSAFPOS_L];

	// 重复模式再次生效需要清除标志位
	if (((usSRegHoldBuf[FCMOD] == FCMODE_OPENLOOP_REPEAT) || (usSRegHoldBuf[FCMOD] == FCMODE_CLOSEDLOOP_REPEAT))
		&& (ForceCtrl.RepeatFlag == 1))
	{
		ForceCtrl.RepeatFlag = 0;
		ModeSW.SwitchFlag = 1;
	}

	// 运行过程中，有异常回退到安全位置
	ForceCtrl_Rollback_Process();

	// 目标位置到达后切换到下一段
	if ((Position_Profile_GetMotionStatus() == MS_FINISH) && (mcFocCtrl.TargetRef == 0)
		&& (ABS(mcFocCtrl.ThetaErr) <= usSRegHoldBuf[PEINPOSRANGE])
		&& (ForceCtrl.RollbackFlag == 0))
	{
		if (ForceCtrl.TimeCounter_EN == 0)
		{
			ForceCtrl.TimeCounter = (int16)usSRegHoldBuf[FCSAFPOSTIME]; // 安全位置等待时间
			ForceCtrl.TimeCounter_EN = 1;
		}
		else if (ForceCtrl.TimeCounter == 0)
		{
			ForceCtrl.Status = FC_SPD_SLOW_FALL;
			ForceCtrl.TimeCounter_EN = 0;
			Position_Profile_SetMotionStatus(MS_READY);
		}
	}
	// 力矩反馈采样作为力矩补偿
	else if ((Position_Profile_GetMotionStatus() == MS_READY)
		&& (0 == usSRegHoldBuf[FCCOMPMODE]))
	{
		ForceCtrl.FrcAdjustComp = (int16)usSRegInBuf[ACTFRC];
	}
}

/**
 * @brief      第二段 S 低速运行至工件接触面
 */
void ForceCtrl_SpdSlowFall_Process(void)
{
	int16 SpdMaxValue = 0;
	int16 SpdMinValue = 0;

	// 切换当前模式为速度模式
	SetReg(usSRegInBuf[DIGINSTATUS], INSTATUS_OPMODECHANGE1, 0);
	SetReg(usSRegInBuf[DIGINSTATUS], INSTATUS_OPMODECHANGE2, INSTATUS_OPMODECHANGE2);

	// 设置低速运行速度和加速度
	ForceCtrl.TestCmdPort = usSRegHoldBuf[FCSLOWSPD];
	ForceCtrl.TestIncPort = usSRegHoldBuf[FCSLOWACC];

	// 速度指令的0.9倍和0.5倍作为ACTVEL的判断阈值
	SpdMaxValue = ForceCtrl.TestCmdPort * 0.9f;
	SpdMinValue = ForceCtrl.TestCmdPort * 0.5f;

	// 故障保护回退安全位置
	ForceCtrl_Rollback_Process();

	// 接触检测阈值到达后切换到下一段
	if (((usSRegHoldBuf[FCMOD] == FCMODE_OPENLOOP_ONCE) || (usSRegHoldBuf[FCMOD] == FCMODE_OPENLOOP_REPEAT))	// 开环力控
		&& (ABS((int16)usSRegInBuf[CMDVEL]) >= SpdMaxValue)
		&& (ABS((int16)usSRegInBuf[ACTVEL]) <= SpdMinValue)
		&& (ForceCtrl.RollbackFlag == 0))
	{
		Motor_SerialIn_StartSuspend();	// 暂停
		ForceCtrl.Status = FC_TOQ_HOLDING;
		ForceCtrl.SwitchCurCmd = (int16)usSRegInBuf[CMDCUR];
	}
	else if (((usSRegHoldBuf[FCMOD] == FCMODE_CLOSEDLOOP_ONCE) || (usSRegHoldBuf[FCMOD] == FCMODE_CLOSEDLOOP_REPEAT)))	// 闭环力控
	{	
		if ((mcSigGen.State == WSTEP_HOLD) 
			&& (ABS((int16)usSRegInBuf[ACTVEL]) <= SpdMinValue) 
			&& ((int16)usSRegInBuf[ACTFRC] >= (int16)usSRegHoldBuf[FCTHRESHOLD]) // 此处不能加绝对值，因为压力反馈在启动的瞬间有负向大于阈值的可能
			&& (ForceCtrl.RollbackFlag == 0))
		{
			Motor_SerialIn_StartSuspend();	// 暂停
			ForceCtrl.Status = FC_TOQ_HOLDING;
			ForceCtrl.SwitchCurCmd = usSRegInBuf[ACTFRC];			
			ForceCtrl.SwitchFrcComp = (int16)usSRegInBuf[MB_IQREF] * 0.8f;	
			
			PI_Control_Clear(&PID_Force); // 用于速度环切到压力环时避免保持着上一拍的PI输出量		
# if FUNC_FORCECTRL_ENABLED
			PI_Control_SetKiSum(&PID_Force, ForceCtrl.SwitchFrcComp);
#endif
		}
		else if (((int16)usSRegInBuf[ACTVEL] >= SpdMaxValue)
			&& (1 == usSRegHoldBuf[FCCOMPMODE]))
		{
			ForceCtrl.FrcAdjustComp = (int16)usSRegInBuf[ACTFRC];
		}
	}
}

/**
 * @brief      第三段 T 在接触面逐渐加压至目标压力然后保压
 */
void ForceCtrl_ToqHolding_Process(void)
{
	// 切换当前模式为转矩模式
	SetReg(usSRegInBuf[DIGINSTATUS], INSTATUS_OPMODECHANGE1, 0);
	SetReg(usSRegInBuf[DIGINSTATUS], INSTATUS_OPMODECHANGE2, 0);

	// 设置目标力和目标力上升斜率
	ForceCtrl.TestCmdPort = usSRegHoldBuf[FCCURCMD];
	ForceCtrl.TestIncPort = usSRegHoldBuf[FCCURINC];

	// 故障保护回退安全位置
	ForceCtrl_Rollback_Process();

	// 目标力到达后切换到下一段
	if (((usSRegHoldBuf[FCMOD] == FCMODE_OPENLOOP_ONCE) || (usSRegHoldBuf[FCMOD] == FCMODE_OPENLOOP_REPEAT))	// 开环力控
		&& (ABS((int16)NFOC_IQ) >= ABS((int16)usSRegHoldBuf[FCCURCMD]))
		&& (ForceCtrl.RollbackFlag == 0))
	{
		if (ForceCtrl.TimeCounter_EN == 0)
		{
			ForceCtrl.TimeCounter = usSRegHoldBuf[FCHOLDTIME]; // 保压时间
			ForceCtrl.TimeCounter_EN = 1;
		}
		else if (ForceCtrl.TimeCounter == 0)
		{
			Motor_SerialIn_StartSuspend();	// 暂停
			ForceCtrl.Status = FC_SPD_SLOW_RISE;
			ForceCtrl.TimeCounter_EN = 0;
		}
	}
	else if (((usSRegHoldBuf[FCMOD] == FCMODE_CLOSEDLOOP_ONCE) || (usSRegHoldBuf[FCMOD] == FCMODE_CLOSEDLOOP_REPEAT))	// 闭环力控
		&& (ForceCtrl.FrcFdb >= (int16)usSRegHoldBuf[FCCURCMD])
		&& (ForceCtrl.RollbackFlag == 0))
	{
		if (ForceCtrl.TimeCounter_EN == 0)
		{
			ForceCtrl.TimeCounter = usSRegHoldBuf[FCHOLDTIME]; // 保压时间
			ForceCtrl.TimeCounter_EN = 1;
		}
		else if (ForceCtrl.TimeCounter == 0)
		{
			Motor_SerialIn_StartSuspend();	// 暂停
			ForceCtrl.Status = FC_SPD_SLOW_RISE;
			ForceCtrl.TimeCounter_EN = 0;

			PI_Spd_Clear();
			PI_Toq_Clear();
		}
	}
}

/**
 * @brief      第四段 S 低速离开工件接触面到达安全位置
 */
void ForceCtrl_SpdSlow_Process(void)
{
	// 切换当前模式为速度模式
	SetReg(usSRegInBuf[DIGINSTATUS], INSTATUS_OPMODECHANGE1, 0);
	SetReg(usSRegInBuf[DIGINSTATUS], INSTATUS_OPMODECHANGE2, INSTATUS_OPMODECHANGE2);

	// 设置低速运行速度和加速度
	ForceCtrl.TestCmdPort = -usSRegHoldBuf[FCSLOWSPD];
	ForceCtrl.TestIncPort = usSRegHoldBuf[FCSLOWACC];

	// 低速运行回到安全位置后切换到下一阶段
	if (ABS((int32)mcFocCtrl.ActualAngle) <= ABS((int32)(((int32)usSRegHoldBuf[FCSAFPOS_H] << 16) | usSRegHoldBuf[FCSAFPOS_L])))
	{
		if (ForceCtrl.TimeCounter_EN == 0)
		{
			ForceCtrl.TimeCounter = (int16)usSRegHoldBuf[FCSAFPOSTIME]; // 安全位置等待时间
			ForceCtrl.TimeCounter_EN = 1;

			ForceCtrl.TestCmdPort = 0;
			ForceCtrl.TestIncPort = (int16)usSRegHoldBuf[FCSLOWACC];
			ModeSW.SwitchFlag = 1;
		}
		else if (ForceCtrl.TimeCounter == 0)
		{
			ForceCtrl.Status = FC_POS_FAST_RISE;
			ForceCtrl.TimeCounter_EN = 0;
		}
	}
}

/**
 * @brief      第五段 P 从安全位置回到工艺初始位置
 */
void ForceCtrl_PosFast_Process(void)
{
	// 切换当前模式为位置模式
	SetReg(usSRegInBuf[DIGINSTATUS], INSTATUS_OPMODECHANGE1, INSTATUS_OPMODECHANGE1);

	// 当前目标位置设为初始位置
	ForceCtrl.MoveDis_H = usSRegHoldBuf[FCINITPOS_H];
	ForceCtrl.MoveDis_L = usSRegHoldBuf[FCINITPOS_L];


	// 运行过程中，有异常回退到安全位置
	ForceCtrl_Rollback_Process();

	// 非循环模式则结束，循环模式目标位置到达后切换到下一段
	if ((Position_Profile_GetMotionStatus() == MS_FINISH) && (mcFocCtrl.TargetRef == 0))
	{
		if (ForceCtrl.TimeCounter_EN == 0)
		{
			ForceCtrl.TimeCounter = (int16)usSRegHoldBuf[FCDWELLTIME]; // 全工艺停留等待时间
			ForceCtrl.TimeCounter_EN = 1;
			ForceCtrl.ResetCnt = 0;
			ForceCtrl.ForceZero_EN = FC_READY;
		}
		else if (ForceCtrl.TimeCounter == 0)
		{
			if (ForceCtrl.ForceZero_EN == FC_READY)
			{
				ForceCtrl.ForceZero_EN = START;
			}
			else if (ForceCtrl.ForceZero_EN == SUCESS)
			{
				ForceCtrl.Status = FC_POS_FAST_FALL;
				Position_Profile_SetMotionStatus(MS_READY);

				if (ForceCtrl.RollbackFlag == 1)
				{
					// 退回后暂停处理，待排查后重新运行
					ForceCtrl.PauseFlag = 1;
					ForceCtrl.RollbackFlag = 0;
				}

				if ((usSRegHoldBuf[FCMOD] == FCMODE_OPENLOOP_REPEAT) || (usSRegHoldBuf[FCMOD] == FCMODE_CLOSEDLOOP_REPEAT))
				{
					ForceCtrl.RepeatFlag = 1;
				}

				ForceCtrl.TimeCounter_EN = 0;
			}

			ForceCtrl_ResetSensor();
		}
	}
}

/**
 * @brief      ForceCtrl_ResetSensor
 */
void ForceCtrl_ResetSensor(void)
{
	int16 FcZeroTime = (int16)usSRegHoldBuf[FCCLRCNT];

	if (ForceCtrl.ForceZero_EN == START)
	{
		if (FcZeroTime <= 0)
		{
			ForceCtrl.ForceZero_EN = SUCESS;
		}
		else
		{
			if (ForceCtrl.ResetCnt >= FcZeroTime) // 延时
			{
				xor_csr(OUT2_GPIO, OUT2_PIN); // 下降沿
				ForceCtrl.ForceZero_EN = SUCESS;
			}
			else if (ForceCtrl.ResetCnt == 0)
			{
				xor_csr(OUT2_GPIO, OUT2_PIN); // 上升沿
			}

			ForceCtrl.ResetCnt++;
		}
	}
}

/**
 * @brief      1、主循环函数调用
 */
void ForceCtrl_RunInit(void)
{
	int32 profileMovDis = 0;             // 运动距离
	
	// 所有三种模式下，上位机点开始运动Motion这位都会置一，点停止运动Motion都会清零
	mcProfile.Flag_Pre = GetReg(mcRegParam.ProfileCtrl, PROF_MOTIONEN);
	mcProfile.Flag = GetReg(usSRegHoldBuf[PROFILECTRL], PROF_MOTIONEN);

	// 位置模式且开始运动
	if (((mcRegParam.WorkMode == POSSERIAL) || (usSRegInBuf[FBOPMODE] == PROFILE_POSITION_MODE))
		&& (mcProfile.Flag || (ModeSW.SwitchFlag == 1)))
	{
		if ((!mcProfile.Flag_Pre) || (ModeSW.SwitchFlag == 1)) // MOTIONEN 上升沿
		{
			ForceCtrl.PauseFlag = 0;

			if (ModeSW.SwitchFlag == 1)
				ModeSW.SwitchFlag = 2;

			profileMovDis = (((int32)ForceCtrl.MoveDis_H << 16) + (uint32)ForceCtrl.MoveDis_L)
				- mcFocCtrl.ActualAngle;

			Motor_Profile_Init(T_PROFILE, profileMovDis, usSRegHoldBuf[PROFILEMAXVEL],
				((int32)usSRegHoldBuf[PROFILEMAXACC_H] << 16) + (uint32)usSRegHoldBuf[PROFILEMAXACC_L], 0);
		}
	}
	// 速度模式或转矩模式且开始运动
	else if (((mcRegParam.WorkMode == VELSERIAL)
		|| (usSRegInBuf[FBOPMODE] == PROFILE_VELOCITY_MODE)
		|| (mcRegParam.WorkMode == CURSERIAL)
		|| (usSRegInBuf[FBOPMODE] == PROFILE_TORQUE_MODE)
#if FUNC_FORCECLOSEDLOOP_ENABLED
		|| (mcRegParam.WorkMode == FRCSERIAL)
#endif
		)
		&& (mcProfile.Flag || (ModeSW.SwitchFlag == 1)))
	{
		if ((!mcProfile.Flag_Pre) || (ModeSW.SwitchFlag == 1)) // MOTIONEN 上升沿
		{
			ForceCtrl.PauseFlag = 0;

			if (ModeSW.SwitchFlag == 1)
				ModeSW.SwitchFlag = 2;

			Motor_SerialIn_Init();
		}
	}

	// 停止运动
	if (!mcProfile.Flag)  // MOTIONEN 下降沿
	{
		if (mcProfile.Flag_Pre)
		{
			if ((mcRegParam.WorkMode == POSSERIAL) ||
				(usSRegInBuf[FBOPMODE] == PROFILE_POSITION_MODE))
			{
				Motor_Profile_StartDeceleration();
			}
			else if ((mcRegParam.WorkMode == VELSERIAL)
				|| (usSRegInBuf[FBOPMODE] == PROFILE_VELOCITY_MODE)
				|| (mcRegParam.WorkMode == CURSERIAL)
				|| (usSRegInBuf[FBOPMODE] == PROFILE_TORQUE_MODE)
#if FUNC_FORCECLOSEDLOOP_ENABLED
				|| (mcRegParam.WorkMode == FRCSERIAL)
#endif
				)
			{
				if (usSRegHoldBuf[FCMOD] && (mcRegParam.WorkMode == CURSERIAL))
				{
					ForceCtrl.SwitchCurCmd = usSRegInBuf[CMDCUR];
					Motor_SerialIn_StartSuspend();	// 力控电流模式下停止为暂停
				}
				else if (usSRegHoldBuf[FCMOD] && (mcRegParam.WorkMode == FRCSERIAL))
				{
					ForceCtrl.SwitchCurCmd = usSRegInBuf[ACTFRC];
					Motor_SerialIn_StartSuspend();	// 力控电流模式下停止为暂停
				}
				else
				{
					Motor_SerialIn_StartDeceleration();	// 其他模式下停止为停机
				}

			}

			McStaSet.SetFlag.StopSetFlag = 1;

			ForceCtrl.PauseFlag = 1;
		}
		else if (McStaSet.SetFlag.StopSetFlag == 1)
		{
			// update MotionStatus
			if (Position_Profile_GetMotionStatus() == MS_FINISH || Position_Profile_GetMotionStatus() == MS_READY)
			{
				mcFocCtrl.State_Count = 0;
				McStaSet.SetFlag.StopSetFlag = 0;
			}
		}
	}
}
#endif // #if FUNC_FORCECTRL_ENABLED

