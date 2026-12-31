/*
 * Copyright (c) 2025-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : ScrewCtrl.c
 * Author        : wynn.wang
 * Date          : 2025-01-18
 * Description   : 电批
 *
 * Record        :
 * V1.0, 2025-01-18, wynn.wang: Created file
 */


/********************************************************************************
 * Header Definition
 ********************************************************************************/
#include <Myproject.h>
/********************************************************************************
 * Macro & Structure Definition
 *******************************************************************************/

#if SPECIAL_ELESCREW_ENABLE
EleScrewTypedf ScrewCtrl;

/********************************************************************************
 * Internal Routine Prototypes
 ********************************************************************************/

void ScrewCtrl_RunInit(void);
void ScrewCtrl_Sample(void);
void ScrewCtrl_Update(void);
void ScrewCtrl_ProtectWarn(void);
void ScrewNear_Process(uint16 ScrewNum);
void ScrewIn_Process(uint16 ScrewNum);
void ScrewHold_Process(uint16 ScrewNum);
void ScrewQuit_Process(uint16 ScrewNum);
void ScrewCtrl_StateMachine(uint16 ScrewNum);


/**
 * @brief      电批功能
 */
void ScrewCtrl_RunInit(void)
{
	int32 profileMovDis;
	// 所有三种模式下，上位机点开始运动Motion这位都会置一，点停止运动Motion都会清零
	mcProfile.Flag_Pre = GetReg(mcRegParam.ProfileCtrl, PROF_MOTIONEN);
	mcProfile.Flag = GetReg(usSRegHoldBuf[PROFILECTRL], PROF_MOTIONEN);

	// 位置模式且开始运动
	if (((mcRegParam.WorkMode == POSSERIAL) ||
		(usSRegInBuf[FBOPMODE] == PROFILE_POSITION_MODE))
		&& (mcProfile.Flag == 1))
	{
		if ((!mcProfile.Flag_Pre) || (ModeSW.SwitchFlag == 1)) // MOTIONEN 上升沿
		{
			ScrewCtrl.PauseFlag = 0;

			if (ModeSW.SwitchFlag == 1)
				ModeSW.SwitchFlag = 2;

			profileMovDis = (((int32)ScrewCtrl.MoveDis_H << 16) + (uint32)ScrewCtrl.MoveDis_L); // 相对位置指令

			Motor_Profile_Init(T_PROFILE, profileMovDis, ScrewCtrl.TestCmdPort,
				((int32)usSRegHoldBuf[PROFILEMAXACC_H] << 16) + (uint32)usSRegHoldBuf[PROFILEMAXACC_L], 0);

			ScrewCtrl.ScrewStatus = RUNING;

		}
	}
	// 速度模式或转矩模式且开始运动
	else if (((mcRegParam.WorkMode == VELSERIAL) ||
		(usSRegInBuf[FBOPMODE] == PROFILE_VELOCITY_MODE) ||
		(mcRegParam.WorkMode == CURSERIAL) || (usSRegInBuf[FBOPMODE] == PROFILE_TORQUE_MODE))
		&& (mcProfile.Flag == 1))
	{
		if ((!mcProfile.Flag_Pre) || (ModeSW.SwitchFlag == 1)) // MOTIONEN 上升沿
		{
			ScrewCtrl.PauseFlag = 0;

			if (ModeSW.SwitchFlag == 1)
				ModeSW.SwitchFlag = 2;

			Motor_SerialIn_Init();
			
			ScrewCtrl.ScrewStatus = RUNING;
			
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
			else if ((mcRegParam.WorkMode == VELSERIAL) ||
				(usSRegInBuf[FBOPMODE] == PROFILE_VELOCITY_MODE) ||
				(mcRegParam.WorkMode == CURSERIAL) || (usSRegInBuf[FBOPMODE] == PROFILE_TORQUE_MODE))
			{
				if (usSRegHoldBuf[ESCMOD] && (mcRegParam.WorkMode == CURSERIAL))
				{
					ScrewCtrl.SwitchCurCmd = usSRegInBuf[CMDCUR];
					Motor_SerialIn_StartSuspend();	// 力控电流模式下停止为暂停
				}
				else
				{
					Motor_SerialIn_StartDeceleration();	// 其他模式下停止为停机
				}

			}

			McStaSet.SetFlag.StopSetFlag = 1;

			ScrewCtrl.PauseFlag = 1;
		}
		else if (McStaSet.SetFlag.StopSetFlag == 1)
		{
			// update MotionStatus
			if (Position_Profile_GetMotionStatus() == MS_FINISH || Position_Profile_GetMotionStatus() == MS_READY)
			{
				mcFocCtrl.State_Count = 0;
				McStaSet.SetFlag.StopSetFlag = 0;

				memset(&ScrewCtrl, 0, sizeof(EleScrewTypedf));

				ScrewCtrl.ScrewStep = SCREW_NEAR_STEP;

				ScrewCtrl.ScrewStatus = READY;
			}
		}
	}
	else  // MOTIONEN 上升沿
	{
		if (!mcProfile.Flag_Pre)
		{
			usSRegHoldBuf[ESCERRCODE] = NOWARN;
		}
	}
}

/**
 * @brief      电批参数更新功能
 */
void ScrewCtrl_Update(void)
{
	uint16 ScrewNum = 0;

	if (usSRegHoldBuf[ESCMOD]) // 0-不开启该功能	1-开启该功能
	{
		ScrewCtrl.CtrlModePre = usSRegHoldBuf[ESCMOD];
		ScrewNum = (usSRegHoldBuf[ESCAXISNUM] - 1) * ESCNUM;

		usSRegHoldBuf[OPMODESWITCH] = 2; // P-S模式

		ScrewCtrl.ScrewRatio = ABS((int32)ScrewCtrl.TestIqMax - (int32)ScrewCtrl.TestIqMin) * 100 / ABS(ScrewCtrl.TestNowAngle - ScrewCtrl.TestLastAngle);

		if (ScrewCtrl.PauseFlag == 1)
		{
			return;
		}

		if (SCREW_NEAR_STEP == ScrewCtrl.ScrewStep)
		{
			ScrewNear_Process(ScrewNum);
		}
		else if (SCREW_IN_STEP == ScrewCtrl.ScrewStep)
		{
			ScrewIn_Process(ScrewNum);
		}
		else if (SCREW_HOLD_STEP == ScrewCtrl.ScrewStep)
		{
			ScrewHold_Process(ScrewNum);
		}
		else if (SCREW_QUIT_STEP == ScrewCtrl.ScrewStep)
		{
			ScrewQuit_Process(ScrewNum);
		}
		else
		{
			memset(&ScrewCtrl, 0, sizeof(EleScrewTypedf));

			ScrewCtrl.ScrewStep = SCREW_NEAR_STEP;

			ScrewCtrl.ScrewStatus = READY;

			usSRegHoldBuf[ESCERRCODE] = NOWARN;

			NFOC_IQMAX = usSRegHoldBuf[VOUTMAX];
			NFOC_IQMIN = usSRegHoldBuf[VOUTMIN];
		}

		ScrewCtrl_StateMachine(ScrewNum);
	}
	else
	{
		if (ScrewCtrl.CtrlModePre)
		{
			ScrewCtrl.CtrlModePre = usSRegHoldBuf[ESCMOD];

			usSRegHoldBuf[OPMODESWITCH] = 0; // 关闭模式切换选择功能

			memset(&ScrewCtrl, 0, sizeof(EleScrewTypedf));

			ScrewCtrl.ScrewStatus = READY;
			ScrewCtrl.ScrewStep = SCREW_NEAR_STEP;

			usSRegHoldBuf[ESCERRCODE] = NOWARN;

			NFOC_IQMAX = usSRegHoldBuf[VOUTMAX];
			NFOC_IQMIN = usSRegHoldBuf[VOUTMIN];
		}
	}

	usSRegInBuf[ESCRATIO] = ScrewCtrl.ScrewRatio;

}

/**
 * @brief
 */
void ScrewNear_Process(uint16 ScrewNum)
{
	// 切换当前模式为速度模式
	SetReg(usSRegInBuf[DIGINSTATUS], INSTATUS_OPMODECHANGE1, 0);
	SetReg(usSRegInBuf[DIGINSTATUS], INSTATUS_OPMODECHANGE2, INSTATUS_OPMODECHANGE2);

	// 更新速度指令和电流阈值
	ScrewCtrl.TestCmdPort = usSRegHoldBuf[ESCLOWSPD1 + ScrewNum]; // 低速运行速度指令
	ScrewCtrl.TestIncPort = usSRegHoldBuf[ESCLOWACC1 + ScrewNum];

	ScrewCtrl.TestToqHold = usSRegHoldBuf[ESCLOWTOQHOLD1 + ScrewNum]; // 低速运行电流阈值
	ScrewCtrl.TestRatioHold = usSRegHoldBuf[ESCRATIOHOLD1 + ScrewNum] * usSRegHoldBuf[CURCOE];
	ScrewCtrl.NearCntHold = usSRegHoldBuf[ESCNEARCNTHOLD1 + ScrewNum];
	ScrewCtrl.OverTimeHold = usSRegHoldBuf[ESCNEAROVERTIMEHOLD1 + ScrewNum];

	NFOC_IQMAX = (int16)(usSRegHoldBuf[ESCLOWTOQLMT1 + ScrewNum]);
	NFOC_IQMIN = (int16)(-usSRegHoldBuf[ESCLOWTOQLMT1 + ScrewNum]);

	if (ScrewCtrl.FirstFlag == 0)
	{
		ScrewCtrl.ScrewSusCnt = 0;
		ScrewCtrl.ScrewLowCnt = 0;

		ScrewCtrl.ScrewStatus = READY;

		ScrewCtrl.FirstFlag = 1;
	}

	// 根据转矩和斜率比判断是否入牙
	if (ABS((int16)NFOC_IQ) >= ABS((int16)ScrewCtrl.TestToqHold)
		|| (ScrewCtrl.TestToqHold == 0))
	{
		if (ScrewCtrl.ScrewRatio >= ScrewCtrl.TestRatioHold)
		{
			ScrewCtrl.ScrewSusCnt++;
		}
		else
		{
			ScrewCtrl.ScrewSusCnt = 0;
		}

		// For Test
//		if (usSRegInBuf[CMDVEL] >= ScrewCtrl.TestCmdPort)
//		{
//		ScrewCtrl.ScrewSusCnt++;
//		}

		// For Test
		if ((ScrewCtrl.ScrewSusCnt >= ScrewCtrl.NearCntHold) && (ScrewCtrl.ScrewStatus == RUNING))
//		if ((ScrewCtrl.ScrewSusCnt >= 1000) && (ScrewCtrl.ScrewStatus == RUNING))
		{
//		ScrewCtrl.ScrewSusCnt = 1000;
			ScrewCtrl.ScrewSusCnt = ScrewCtrl.NearCntHold;

			Motor_SerialIn_StartDeceleration();	// 暂停

			if (ScrewCtrl.SerialInStatus == MS_FINISH)
			{
				ScrewCtrl.ScrewStatus = DONE;

				ScrewCtrl.ScrewSusCnt = 0;
			}
		}
	}

	// 超时将被视为故障情况，会自动退出
	if ((ScrewCtrl.ScrewLowCnt >= ScrewCtrl.OverTimeHold) && (ScrewCtrl.OverTimeHold != 0) && (ScrewCtrl.ScrewStatus == RUNING))
	{
		ScrewCtrl.ScrewLowCnt = ScrewCtrl.OverTimeHold;

		Motor_SerialIn_StartDeceleration(); // 暂停

		if (ScrewCtrl.SerialInStatus == MS_FINISH)
		{
			ScrewCtrl.ScrewStatus = ERROR;

			usSRegHoldBuf[ESCERRCODE] = NEAROVERTIME;

			ScrewCtrl.ScrewLowCnt = 0;
		}
	}
}

/**
 * @brief
 */
void ScrewIn_Process(uint16 ScrewNum)
{
	// 切换当前模式为位置模式
	SetReg(usSRegInBuf[DIGINSTATUS], INSTATUS_OPMODECHANGE1, INSTATUS_OPMODECHANGE1);

	// 更新速度指令和电流阈值
	ScrewCtrl.MoveDis_H = usSRegHoldBuf[ESCHIGHPOS1_H + ScrewNum];
	ScrewCtrl.MoveDis_L = usSRegHoldBuf[ESCHIGHPOS1_L + ScrewNum];
	ScrewCtrl.TestIncPort = usSRegHoldBuf[ESCHIGHACC1 + ScrewNum];
	ScrewCtrl.TestCmdPort = usSRegHoldBuf[ESCHIGHSPD1 + ScrewNum]; // 高速运行速度指令
	ScrewCtrl.TestToqHold = usSRegHoldBuf[ESCHIGHTOQHOLD1 + ScrewNum]; // 高速运行电流阈值
	ScrewCtrl.EnterCntHold = usSRegHoldBuf[ESCENTERCNTHOLD1 + ScrewNum]; // 旋入成功计时器阈值
	ScrewCtrl.OverTimeHold = usSRegHoldBuf[ESCENTEROVERTIMEHOLD1 + ScrewNum];

	NFOC_IQMAX = (int16)(usSRegHoldBuf[ESCHIGHTOQLMT1 + ScrewNum]);
	NFOC_IQMIN = (int16)(-usSRegHoldBuf[ESCHIGHTOQLMT1 + ScrewNum]);

	if (ScrewCtrl.FirstFlag == 0)
	{
		ScrewCtrl.ScrewSusCnt = 0;
		ScrewCtrl.ScrewHighCnt = 0;
		ScrewCtrl.ScrewPyInCnt = 0;

		ScrewCtrl.ScrewStatus = READY;

		ScrewCtrl.FirstFlag = 1;
	}

	// 目标位置到达后切换到下一段
	if ((Position_Profile_GetMotionStatus() == MS_FINISH) && (mcFocCtrl.TargetRef == 0))
	{
		if (ABS(mcFocCtrl.ThetaErr) <= usSRegHoldBuf[PEINPOSRANGE]
			|| (usSRegHoldBuf[PEINPOSRANGE] == 0))
		{
			if (ABS((int16)NFOC_IQ) >= ABS((int16)ScrewCtrl.TestToqHold)
				|| (ScrewCtrl.TestToqHold == 0))
			{
				ScrewCtrl.ScrewSusCnt++;
				if (ScrewCtrl.ScrewPyInCnt > 0) ScrewCtrl.ScrewPyInCnt--;
			}
			else
			{
				ScrewCtrl.ScrewPyInCnt++;
				if (ScrewCtrl.ScrewSusCnt > 0) ScrewCtrl.ScrewSusCnt--;
			}
		}
		else
		{
			ScrewCtrl.ScrewSusCnt = 0;
			ScrewCtrl.ScrewPyInCnt = 0;

			// 电机静止时，切到下一步骤
			if ((ABS((int16)usSRegInBuf[ACTVEL]) <= (int16)usSRegHoldBuf[ESCFINALSPDHOLD1 + ScrewNum])
				&& (ABS((int16)NFOC_IQ) < ABS((int16)ScrewCtrl.TestToqHold))
				&& (ScrewCtrl.TestToqHold != 0))
			{
				ScrewCtrl.ScrewPnInCnt++;
			}
			else
			{
				ScrewCtrl.ScrewPnInCnt = 0;
			}
		}

		if ((ScrewCtrl.ScrewSusCnt >= ScrewCtrl.EnterCntHold) && (ScrewCtrl.ScrewStatus == RUNING))
		{
			ScrewCtrl.ScrewStatus = DONE;

			ScrewCtrl.ScrewSusCnt = 0;
			ScrewCtrl.ScrewPyInCnt = 0;
			ScrewCtrl.ScrewPnIyCnt = 0;

			Position_Profile_SetMotionStatus(MS_READY);
		}
	}
	else
	{
		if (ABS((int16)NFOC_IQ) >= ABS((int16)ScrewCtrl.TestToqHold) && (ScrewCtrl.TestToqHold != 0))
		{
			ScrewCtrl.ScrewPnIyCnt++;
		}
		else
		{
			if (ScrewCtrl.ScrewPnIyCnt > 0) ScrewCtrl.ScrewPnIyCnt--;
		}
	}

	// 超时将被视为故障情况，会自动退出
	if ((ScrewCtrl.ScrewHighCnt >= ScrewCtrl.OverTimeHold) && (ScrewCtrl.OverTimeHold != 0) && (ScrewCtrl.ScrewStatus == RUNING))
	{
		ScrewCtrl.ScrewHighCnt = ScrewCtrl.OverTimeHold;

		Motor_Profile_StartDeceleration(); // 暂停

		if ((Position_Profile_GetMotionStatus() == MS_FINISH) && (mcFocCtrl.TargetRef == 0))
		{
			ScrewCtrl.ScrewHighCnt = 0;

			// 故障码显示
			usSRegHoldBuf[ESCERRCODE] = ENTEROVERTIME;

			ScrewCtrl.ScrewStatus = ERROR;
		}
	}

	if ((ScrewCtrl.ScrewPnIyCnt >= ScrewCtrl.EnterCntHold) && (ScrewCtrl.ScrewStatus == RUNING))
	{
		ScrewCtrl.ScrewPnIyCnt = ScrewCtrl.EnterCntHold;

		Motor_Profile_StartDeceleration(); // 暂停

		if ((Position_Profile_GetMotionStatus() == MS_FINISH) && (mcFocCtrl.TargetRef == 0))
		{
			ScrewCtrl.ScrewPnIyCnt = 0;

			// 故障码显示
			usSRegHoldBuf[ESCERRCODE] = POSNOTOQYES;

			ScrewCtrl.ScrewStatus = ERROR;
		}
	}

	if ((ScrewCtrl.ScrewPyInCnt >= ScrewCtrl.EnterCntHold) && (ScrewCtrl.ScrewStatus == RUNING))
	{
		ScrewCtrl.ScrewPyInCnt = ScrewCtrl.EnterCntHold;

//		Motor_Profile_StartDeceleration(); // 暂停

//		if ((Position_Profile_GetMotionStatus() == MS_FINISH) && (mcFocCtrl.TargetRef == 0))
		{
			ScrewCtrl.ScrewPyInCnt = 0;

			// 故障码显示
			usSRegHoldBuf[ESCERRCODE] = POSYESTOQNO;

			ScrewCtrl.ScrewStatus = ERROR;
		}
	}

	if ((ScrewCtrl.ScrewPnInCnt >= ScrewCtrl.EnterCntHold) && (ScrewCtrl.ScrewStatus == RUNING))
	{
		ScrewCtrl.ScrewPnInCnt = ScrewCtrl.EnterCntHold;

//	    Motor_Profile_StartDeceleration(); // 暂停

//		if ((Position_Profile_GetMotionStatus() == MS_FINISH) && (mcFocCtrl.TargetRef == 0))
		{
			ScrewCtrl.ScrewPnInCnt = 0;

			// 故障码显示
			usSRegHoldBuf[ESCERRCODE] = POSNOTOQNO;

			ScrewCtrl.ScrewStatus = ERROR;
		}
	}
}

/**
 * @brief
 */
void ScrewHold_Process(uint16 ScrewNum)
{
    // 切换当前模式为速度模式
	SetReg(usSRegInBuf[DIGINSTATUS], INSTATUS_OPMODECHANGE1, 0);
	SetReg(usSRegInBuf[DIGINSTATUS], INSTATUS_OPMODECHANGE2, INSTATUS_OPMODECHANGE2);

     // 更新速度指令和电流阈值
	ScrewCtrl.TestCmdPort = usSRegHoldBuf[ESCFINALSPD1 + ScrewNum]; // 锁紧运行速度指令
	ScrewCtrl.TestToqHold = usSRegHoldBuf[ESCFINALTOQHOLD1 + ScrewNum]; // 锁紧运行电流阈值
	ScrewCtrl.TestSpdHold = usSRegHoldBuf[ESCFINALSPDHOLD1 + ScrewNum]; // 电批拧紧零速阈值
	ScrewCtrl.FinaCntHold = usSRegHoldBuf[ESCFINALCNTHOLD1 + ScrewNum];
	ScrewCtrl.OverTimeHold = usSRegHoldBuf[ESCFINALOVERTIMEHOLD1 + ScrewNum];
	ScrewCtrl.TestIncPort = usSRegHoldBuf[ESCHOLDACC1 + ScrewNum];

	NFOC_IQMAX = (int16)(usSRegHoldBuf[ESCFINALTOQLMT1 + ScrewNum]);
	NFOC_IQMIN = (int16)(-usSRegHoldBuf[ESCFINALTOQLMT1 + ScrewNum]);

	if (ScrewCtrl.FirstFlag == 0)
	{
		ScrewCtrl.ScrewSusCnt = 0;
		ScrewCtrl.ScrewFinaCnt = 0;

		ScrewCtrl.ScrewStatus = READY;

		ScrewCtrl.FirstFlag = 1;
	}

	// 目标力到达后切换到下一段
	if (ABS((int16)NFOC_IQ) >= ABS((int16)ScrewCtrl.TestToqHold)
		|| (ScrewCtrl.TestToqHold == 0))
	{
		if (ABS(usSRegInBuf[ACTVEL]) <= ScrewCtrl.TestSpdHold
			|| (ScrewCtrl.TestSpdHold == 0))
		{
			ScrewCtrl.ScrewSusCnt++;
		}
		else
		{
			ScrewCtrl.ScrewSusCnt = 0;
		}

		if ((ScrewCtrl.ScrewSusCnt >= ScrewCtrl.FinaCntHold) && (ScrewCtrl.ScrewStatus == RUNING))
		{
			Motor_SerialIn_StartDeceleration(); // 暂停

			if (ScrewCtrl.SerialInStatus == MS_FINISH)
			{
				ScrewCtrl.ScrewStatus = DONE;

				ScrewCtrl.ScrewSusCnt = 0;
			}
		}
	}

	// 超时将被视为故障情况，会自动退出
	if ((ScrewCtrl.ScrewFinaCnt >= ScrewCtrl.OverTimeHold) && (ScrewCtrl.OverTimeHold != 0) && (ScrewCtrl.ScrewStatus == RUNING))
	{
		ScrewCtrl.ScrewFinaCnt = ScrewCtrl.OverTimeHold;

		Motor_SerialIn_StartDeceleration(); // 暂停

		if (ScrewCtrl.SerialInStatus == MS_FINISH)
		{
			ScrewCtrl.ScrewStatus = ERROR;

			// 故障码显示
			usSRegHoldBuf[ESCERRCODE] = HOLDROVERTIME;

			ScrewCtrl.ScrewFinaCnt = 0;
		}
	}

}

/**
 * @brief
 */
void ScrewQuit_Process(uint16 ScrewNum)
{
	int32 MoveDist = 0;

	if (SCREW_QUIT_STEP != ScrewCtrl.ScrewStepLatch)
	{
		// 切换当前模式为位置模式
		SetReg(usSRegInBuf[DIGINSTATUS], INSTATUS_OPMODECHANGE1, INSTATUS_OPMODECHANGE1);

		// 更新反向指令
		MoveDist = ((int32)usSRegHoldBuf[ESCHIGHPOS1_H + ScrewNum] << 16) + (uint32)usSRegHoldBuf[ESCHIGHPOS1_L + ScrewNum];
		MoveDist = 0 - MoveDist;
		ScrewCtrl.MoveDis_H = MoveDist >> 16;;
		ScrewCtrl.MoveDis_L = MoveDist & 0xFFFF;
		ScrewCtrl.TestCmdPort = usSRegHoldBuf[ESCHIGHSPD1 + ScrewNum]; // 高速运行速度指令
		ScrewCtrl.TestIncPort = usSRegHoldBuf[ESCHIGHACC1 + ScrewNum];
		ScrewCtrl.TestToqHold = (int16)I_Value(usSRegHoldBuf[RESERVED10]);
		ScrewCtrl.TestRatioHold = usSRegHoldBuf[RESERVED3] * usSRegHoldBuf[CURCOE] / 100;

		if (ScrewCtrl.FirstFlag == 0)
		{
			ScrewCtrl.ScrewStatus = READY;

			ModeSW.SwitchFlag = 1;

			ScrewCtrl.FirstFlag = 1;
		}

		// 目标位置到达后，电流比小于入牙阈值时，切换到下一段
		if (((Position_Profile_GetMotionStatus() == MS_FINISH) && (mcFocCtrl.TargetRef == 0)) && 
		(ScrewCtrl.ScrewStatus == RUNING))
		{
			// if ((ScrewCtrl.ScrewRatio <= ScrewCtrl.TestRatioHold) || (ABS((int16)NFOC_IQ) <= ABS((int16)ScrewCtrl.TestToqHold)))
			if (ABS(mcFocCtrl.ThetaErr) <= usSRegHoldBuf[PEINPOSRANGE])
			{
				ScrewCtrl.ScrewStatus = DONE;

				Position_Profile_SetMotionStatus(MS_READY);
			}
		}
	}
	else
	{
		ScrewCtrl.ScrewStatus = ERROR;

				// 故障码显示
		usSRegHoldBuf[ESCERRCODE] = QUITFAIL;

		ClrBit(usSRegHoldBuf[PROFILECTRL], PROF_MOTIONEN);
	}
}
/**
 * @brief
 */
void ScrewCtrl_StateMachine(uint16 ScrewNum)
{
	// 成功将会进入下一阶段
	if (DONE == ScrewCtrl.ScrewStatus)
	{
		// 锁存上一阶段的模式
		ScrewCtrl.ScrewStepLatch = ScrewCtrl.ScrewStep;

		if (SCREW_NEAR_STEP == ScrewCtrl.ScrewStep)
		{
			ScrewCtrl.ScrewStep = SCREW_IN_STEP;

			ScrewCtrl.ScrewLowCnt = 0;

			ScrewCtrl.FirstFlag = 0;
		}
		else if (SCREW_IN_STEP == ScrewCtrl.ScrewStep)
		{
			ScrewCtrl.ScrewStep = SCREW_HOLD_STEP;

			ScrewCtrl.ScrewHighCnt = 0;

			ScrewCtrl.FirstFlag = 0;
		}
		else if (SCREW_HOLD_STEP == ScrewCtrl.ScrewStep)
		{
			ClrBit(usSRegHoldBuf[PROFILECTRL], PROF_MOTIONEN);

			usSRegInBuf[ESCACTPOS1_H] = mcFocCtrl.ActualAngle >> 16;
			usSRegInBuf[ESCACTPOS1_L] = mcFocCtrl.ActualAngle & 0xFFFF;
		}
		else if (SCREW_QUIT_STEP == ScrewCtrl.ScrewStep)
		{
			ClrBit(usSRegHoldBuf[PROFILECTRL], PROF_MOTIONEN);
		}
	}
	else if (ERROR == ScrewCtrl.ScrewStatus)
	{
		// 锁存上一阶段的模式
		ScrewCtrl.ScrewStepLatch = ScrewCtrl.ScrewStep;

		// 电机静止时，切到下一步骤
		if (ABS((int16)usSRegInBuf[ACTVEL]) <= (int16)usSRegHoldBuf[ESCFINALSPDHOLD1 + ScrewNum])
		{
			Position_Profile_SetMotionStatus(MS_READY);

			ScrewCtrl.ScrewStep = SCREW_QUIT_STEP;

			ScrewCtrl.FirstFlag = 0;
		}
	}
}
/**
 * @brief
 */
void ScrewCtrl_ProtectWarn(void)
{
	if (usSRegHoldBuf[ESCMOD]) // 0-不开启该功能	1-开启该功能
	{
		if (SCREW_NEAR_STEP == ScrewCtrl.ScrewStep)
		{
			if (ScrewCtrl.ScrewStatus == RUNING)
			{
				ScrewCtrl.ScrewLowCnt++;
			}
			else
			{
				ScrewCtrl.ScrewLowCnt = 0;
			}
		}
		else if (SCREW_IN_STEP == ScrewCtrl.ScrewStep)
		{
			if (ScrewCtrl.ScrewStatus == RUNING)
			{
				ScrewCtrl.ScrewHighCnt++;
			}
			else
			{
				ScrewCtrl.ScrewHighCnt = 0;
			}
		}
		else if (SCREW_HOLD_STEP == ScrewCtrl.ScrewStep)
		{
			if (ScrewCtrl.ScrewStatus == RUNING)
			{
				ScrewCtrl.ScrewFinaCnt++;
			}
			else
			{
				ScrewCtrl.ScrewFinaCnt = 0;
			}
		}
		else
		{

		}
	}
	else
	{
		ScrewCtrl.ScrewLowCnt = 0;
		ScrewCtrl.ScrewHighCnt = 0;
		ScrewCtrl.ScrewFinaCnt = 0;
	}
}
/**
 * @brief
 */
void ScrewCtrl_Sample(void)
{
	int16 IqFdb = 0;
	uint16 SampleTime = 0;

	if (usSRegHoldBuf[ESCMOD]) // 0-不开启该功能	1-开启该功能
	{
		IqFdb = NFOC_IQ;
		SampleTime = PWM_FREQUENCY * usSRegHoldBuf[ESCSAMPLETIME];

		if (ScrewCtrl.SampleCnt >= SampleTime)
		{
			ScrewCtrl.SampleCnt = 0;

			ScrewCtrl.TestIqMax = ScrewCtrl.SampleIqMax;
			ScrewCtrl.TestIqMin = ScrewCtrl.SampleIqMin;

			ScrewCtrl.TestLastAngle = ScrewCtrl.TestNowAngle;
			ScrewCtrl.TestNowAngle = mcFocCtrl.ActualAngle;
		}
		else
		{
			if (ScrewCtrl.SampleCnt == 0)
			{
				ScrewCtrl.SampleIqMax = IqFdb;
				ScrewCtrl.SampleIqMin = IqFdb;
			}

			ScrewCtrl.SampleCnt++;

			if (IqFdb > ScrewCtrl.SampleIqMax) ScrewCtrl.SampleIqMax = IqFdb;
			if (IqFdb < ScrewCtrl.SampleIqMin) ScrewCtrl.SampleIqMin = IqFdb;
		}

	}
	else
	{
		ScrewCtrl.SampleCnt = 0;
		ScrewCtrl.SampleIqMax = 0;
		ScrewCtrl.SampleIqMin = 0;
		ScrewCtrl.TestIqMax = 0;
		ScrewCtrl.TestIqMin = 0;
		ScrewCtrl.TestLastAngle = 0;
		ScrewCtrl.TestNowAngle = 0;
	}

}

#endif //#if SPECIAL_ELESCREW_ENABLE

