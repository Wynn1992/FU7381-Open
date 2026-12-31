/*
 * Copyright (c) 2026-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : ControlAPI.c
 * Author        : Summer
 * Date          : 2026-05-11
 * Description   : This file contains all the API function used for Motor Control.
 *
 * Record        :
 * V1.0, 2026-05-11, Summer: Created file
 */



/********************************************************************************
 * Header Definition
 ********************************************************************************/

#include "ControlAPI.h"


/********************************************************************************
 * Macro & Structure Definition
 *******************************************************************************/

ElecAngCalTypedef ElecAngCal;


/********************************************************************************
 * Internal Routine Prototypes
 ********************************************************************************/
int16 ElecAngCal_realize(int32 PosSingle, int32 PosMulti);
int16 PI_Control_realize(PIControlSimple* p, int16 Cmd, int16 Act);
void PI_Control_Clear(PIControlSimple* p);
void PI_Control_SetKiSum(PIControlSimple* p, int16 kiSum);


/**
 * @brief      根据当前编码器计算电角度值
 * @param[in]  PosSingle    编码器值低32位
 * @param[in]  PosMulti    编码器值高32位
 * @return     电角度值
 */
int16 ElecAngCal_realize(int32 PosSingle, int32 PosMulti)
{
	int32 thetaTemp;    // Elec Angle
	
	if ((*ElecAngCal.pElecAngMW) == 0)
	{
		thetaTemp = PosSingle % (*ElecAngCal.pEncRes);
		thetaTemp = thetaTemp % (*ElecAngCal.pAngToCnt);
	}
	else
	{
		thetaTemp = (uint32) PosSingle % (*ElecAngCal.pEncRes);
		thetaTemp = (uint32) thetaTemp % (*ElecAngCal.pAngToCnt);
	}
	thetaTemp = (thetaTemp * (*ElecAngCal.pElecAngSW)) >> 16;
	thetaTemp += (PosMulti * (*ElecAngCal.pElecAngMW)) >> 15;

	if (*ElecAngCal.pElecAngDir)
		thetaTemp = -thetaTemp;

	return (int16)thetaTemp;
}


/**
 * @brief      执行位置式PI控制算法：根据目标值与实际值的偏差计算比例项、 积分项，累加后输出控制量
 * @param[in]  p    PIControlSimple 类型的有效PI控制实例指针
 * @param[in]  Cmd    目标控制值
 * @param[in]  Act    实际反馈值
 * @return     本次控制周期计算出的PI控制输出值
 */
int16 PI_Control_realize(PIControlSimple* p, int16 Cmd, int16 Act)
{
	int32 Valuetemp = 0;
	int32 temp = 0;

	p->ErrValue = Cmd - Act;

	p->ValuetempKi = (int32)p->ErrValue * (int32)(*p->pKi);
	p->ValuetempKi = p->ValuetempKi >> (p->KiRank - p->KpRank); // 注意KiQVal应 >= KpQVal

	p->Valuetemp3 = (int32)p->ErrValue * (int32)(*p->pKp);

	if (p->LimitFlag == 0)
	{
		p->Valuetemp4 += p->ValuetempKi;
	}
	else if ((p->LimitFlag == 1) && (p->ErrValue < 0))
	{
		p->Valuetemp4 += p->ValuetempKi;
	}
	else if ((p->LimitFlag == 2) && (p->ErrValue > 0))
	{
		p->Valuetemp4 += p->ValuetempKi;
	}

	temp = p->DeSatur; // Q12
	temp = temp << p->KpRank;

	if (p->Valuetemp4 >= temp)
	{
		p->Valuetemp4 = temp;
	}
	else if (p->Valuetemp4 <= (0 - temp))
	{
		p->Valuetemp4 = 0 - temp;
	}

	p->Valuetemp1 = p->Valuetemp3 + p->Valuetemp4;

	// PI限幅处理
	if (p->Valuetemp1 > p->ValueMax32)
	{
		p->Valuetemp1 = p->ValueMax32;
		p->LimitFlag = 1;
	}
	else if (p->Valuetemp1 < p->ValueMin32)
	{
		p->Valuetemp1 = p->ValueMin32;
		p->LimitFlag = 2;
	}
	else
	{
		p->LimitFlag = 0;
	}

	if (p->Valuetemp1 < 0)
	{
		Valuetemp = (int32)(-((-(int32)p->Valuetemp1) >> p->KpRank));
	}
	else
	{
		Valuetemp = (int32)((int32)p->Valuetemp1 >> p->KpRank);
	}

	return (int16)Valuetemp;
}


/**
 * @brief      PI控制变量清零
 * @param[in]  p    PIControlSimple 类型的有效PI控制实例指针
 */
void PI_Control_Clear(PIControlSimple* p)
{
	// Clear PI
	p->Valuetemp1 = 0; // 用于速度环切到压力环时避免保持着上一拍的PI输出量
	p->Valuetemp3 = 0;
	p->Valuetemp4 = 0;
}


/**
 * @brief      外部干预位置式PI控制的积分状态：主要用于控制过程中紧急 复位/切换目标时消除积分饱和遗留值、调试阶段手动预加载合理积分量
 * @param[in]  p    PIControlSimple 类型的有效PI控制实例指针
 * @param[in]  kiSum    要强制覆盖的PI控制内部积分累计项新值
 */
void PI_Control_SetKiSum(PIControlSimple* p, int16 kiSum)
{
	p->Valuetemp4 = (int32) kiSum << KP_RANK;
}