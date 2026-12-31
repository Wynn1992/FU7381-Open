/*
 * Copyright (c) 2023-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : DeadTimeCompensation.c
 * Author        : ThinkPad
 * Date          : 2023-6-4
 * Description   : This file contains Dead Time Compensation.
 *
 * Record        :
 * V1.0, 2023-6-4, Summer: Created file
 */

/********************************************************************************
 * Header Definition
 ********************************************************************************/
#include "DeadTimeCompensation.h"
#include "Math.h"


/********************************************************************************
* Macro & Structure Definition
*******************************************************************************/
#define IdqLpfK             (15)          //0.001       //
#define IdqLpfK_Q15         _Q15(_2PI*IdqLpfK*PWM_CYCLE/1000000.0)

#define Td                  (PWM_DEADTIME)//us
#define Ton                 (0.38)//us //0.56  //0.071
#define Toff                (0.7)//us   //1.12  //0.106

#define Thetaerr			(0.1)//rad   //0.1

#define ThetaRange1_1       _Q15(((-_PI / 6.0 / _PI) + (Thetaerr / _PI)))
#define ThetaRange1_2       _Q15(((_PI / 6.0 / _PI) - (Thetaerr / _PI)))
#define ValfacomK1			_Q15(4.0 / 3.0 * (Td + Ton - Toff) / PWM_CYCLE)
#define VbeltacomK1			_Q15(0.0)

#define ThetaRange2_1       _Q15(((_PI / 6.0 / _PI) - (Thetaerr / _PI)))
#define ThetaRange2_2       _Q15(((_PI / 6.0 / _PI) + (Thetaerr / _PI)))
#define ValfacomK2			_Q15(-(Td + Ton - Toff) / PWM_CYCLE / (3.0 * Thetaerr / _PI))
#define ValfacomTheta2		_Q15((-(_PI / 6.0 / _PI) - (Thetaerr / _PI)))
#define ValfacomK2_1		_Q15(2.0 / 3.0 * (Td + Ton - Toff) / PWM_CYCLE)
#define VbeltacomK2			_Q15((Td + Ton - Toff) / PWM_CYCLE / (1.732 * Thetaerr / _PI))
#define VbeltacomTheta2		_Q15((-(_PI / 6.0 / _PI) + (Thetaerr / _PI)))

#define ThetaRange3_1       _Q15(((_PI / 6.0 / _PI) + (Thetaerr / _PI)))
#define ThetaRange3_2       _Q15(((_PI / 2.0 / _PI) - (Thetaerr / _PI)))
#define ValfacomK3			_Q15(2.0 / 3.0 * (Td + Ton - Toff) / PWM_CYCLE)
#define VbeltacomK3			_Q15(2.0 / 1.732 * (Td + Ton - Toff) / PWM_CYCLE)

#define ThetaRange4_1       _Q15(((_PI / 2.0 / _PI) - (Thetaerr / _PI)))
#define ThetaRange4_2       _Q15(((_PI / 2.0 / _PI) + (Thetaerr / _PI)))
#define ValfacomK4			_Q15(-(2.0 * (Td + Ton - Toff) / PWM_CYCLE) / (3.0 * Thetaerr / _PI))
#define ValfacomTheta4		_Q15(-_PI / 2.0 / _PI)
#define VbeltacomK4			_Q15(2.0 / 1.732 * (Td + Ton - Toff) / PWM_CYCLE)

#define ThetaRange5_1       _Q15(((_PI / 2.0 / _PI) + (Thetaerr / _PI)))
#define ThetaRange5_2       _Q15(((5.0 * _PI / 6.0 / _PI) - (Thetaerr / _PI)))
#define ValfacomK5			_Q15(-2.0 / 3.0 * (Td + Ton - Toff) / PWM_CYCLE)
#define VbeltacomK5			_Q15(2.0 / 1.732 * (Td + Ton - Toff) / PWM_CYCLE)

#define ThetaRange6_1       _Q15(((5.0 * _PI / 6.0 / _PI) - (Thetaerr / _PI)))
#define ThetaRange6_2       _Q15(((5.0 * _PI / 6.0 / _PI) + (Thetaerr / _PI)))
#define ValfacomK6			_Q15(-(Td + Ton - Toff) / PWM_CYCLE / (3.0 * Thetaerr / _PI))
#define ValfacomTheta6		_Q15((-(5.0 * _PI / 6.0 / _PI) + (Thetaerr / _PI)))
#define ValfacomK6_1		_Q15(-2.0 / 3.0 * (Td + Ton - Toff) / PWM_CYCLE)
#define VbeltacomK6			_Q15(-(Td + Ton - Toff) / PWM_CYCLE / (1.732 * Thetaerr / _PI))
#define VbeltacomTheta6		_Q15((-(5.0 * _PI / 6.0 / _PI) - (Thetaerr / _PI)))

#define ThetaRange7_1       _Q15(((5.0 * _PI / 6.0 / _PI) + (Thetaerr / _PI)))
#define ThetaRange7_2       _Q15(_PI / _PI)
#define ValfacomK7			_Q15(-4.0 / 3.0 * (Td + Ton - Toff) / PWM_CYCLE)
#define VbeltacomK7			_Q15(0.0)

#define ThetaRange8_1       _Q15(-_PI / _PI)
#define ThetaRange8_2       _Q15(((-5.0 * _PI / 6.0 / _PI) - (Thetaerr / _PI)))
#define ValfacomK8			_Q15(-4.0 / 3.0 * (Td + Ton - Toff) / PWM_CYCLE)
#define VbeltacomK8			_Q15(0.0)

#define ThetaRange9_1       _Q15(((-5.0 * _PI / 6.0 / _PI) - (Thetaerr / _PI)))
#define ThetaRange9_2       _Q15(((-5.0 * _PI / 6.0 / _PI) + (Thetaerr / _PI)))
#define ValfacomK9			_Q15((Td + Ton - Toff) / PWM_CYCLE / (3.0 * Thetaerr / _PI))
#define ValfacomTheta9		_Q15(((5.0 * _PI / 6.0 / _PI) - (Thetaerr / _PI)))
#define ValfacomK9_1		_Q15(-2.0 / 3.0 * (Td + Ton - Toff) / PWM_CYCLE)
#define VbeltacomK9			_Q15(-(Td + Ton - Toff) / PWM_CYCLE / (1.732 * Thetaerr / _PI))
#define VbeltacomTheta9		_Q15(((5.0 * _PI / 6.0 / _PI) + (Thetaerr / _PI)))

#define ThetaRange10_1      _Q15(((-5.0 * _PI / 6.0 / _PI) + (Thetaerr / _PI)))
#define ThetaRange10_2      _Q15(((-_PI / 2.0 / _PI) - (Thetaerr / _PI)))
#define ValfacomK10			_Q15(-2.0 / 3.0 * (Td + Ton - Toff) / PWM_CYCLE)
#define VbeltacomK10		_Q15(-2.0 / 1.732 * (Td + Ton - Toff) / PWM_CYCLE)

#define ThetaRange11_1      _Q15(((-_PI / 2.0 / _PI) - (Thetaerr / _PI)))
#define ThetaRange11_2      _Q15(((-_PI / 2.0 / _PI) + (Thetaerr / _PI)))
#define ValfacomK11			_Q15((2.0 * (Td + Ton - Toff) / PWM_CYCLE) / (3.0 * Thetaerr / _PI))
#define ValfacomTheta11		_Q15(_PI / 2.0 / _PI)
#define VbeltacomK11		_Q15(-2.0 / 1.732 * (Td + Ton - Toff) / PWM_CYCLE)

#define ThetaRange12_1      _Q15(((-_PI / 2.0 / _PI) + (Thetaerr / _PI)))
#define ThetaRange12_2      _Q15(((-_PI / 6.0 / _PI) - (Thetaerr / _PI)))
#define ValfacomK12			_Q15(2.0 / 3.0 * (Td + Ton - Toff) / PWM_CYCLE)
#define VbeltacomK12		_Q15(-2.0 / 1.732 * (Td + Ton - Toff) / PWM_CYCLE)

#define ThetaRange13_1      _Q15(((-_PI / 6.0 / _PI) - (Thetaerr / _PI)))
#define ThetaRange13_2      _Q15(((-_PI / 6.0 / _PI) + (Thetaerr / _PI)))
#define ValfacomK13			_Q15((Td + Ton - Toff) / PWM_CYCLE / (3.0 * Thetaerr / _PI))
#define ValfacomTheta13		_Q15(((_PI / 6.0 / _PI) + (Thetaerr / _PI)))
#define ValfacomK13_1		_Q15(2.0 / 3.0 * (Td + Ton - Toff) / PWM_CYCLE)
#define VbeltacomK13		_Q15((Td + Ton - Toff) / PWM_CYCLE / (1.732 * Thetaerr / _PI))
#define VbeltacomTheta13	_Q15(((_PI / 6.0 / _PI) - (Thetaerr / _PI)))


typedef struct
{
	int32 UalfaCompValue;
	int32 UbeltaCompValue;

	//	int16 IqLpf;
	//	int16 IdLpf;
	int16 IsAndIdTheta;
	int16 IsAndIalfaTheta;
	int16 IsMinLevel;
	int8 DeadTimeCompensationStart;         //死区补偿开始标志位
} DeadTimeCompensationVarible;

typedef struct
{
	int16 Yk;          //滤波后的数据
	int16 PREYk;       //上一次的滤波值
	int16 K;           //滤波系数
} LPFControl;


DeadTimeCompensationVarible DeadTimeCompensation;
LPFControl IdLpf;
LPFControl IqLpf;


/********************************************************************************
* Internal Routine Prototypes
********************************************************************************/
void IDQ_LPF_Init(void);
int16 IDQ_LPF_Software(LPFControl* p, int16 Input);
void DeadTimeCompensationInit(int16 DeadCompCurr);
void DeadTimeCompensationController(int16 Theta, int16 Id, int16 Iq);


/**
 * @brief      初始化IDIQ滤波器
 */
void IDQ_LPF_Init(void)
{
	memset(&IdLpf, 0, sizeof(LPFControl));
	IdLpf.K = IdqLpfK_Q15;
	memset(&IqLpf, 0, sizeof(LPFControl));
	IqLpf.K = IdqLpfK_Q15;
}


/**
 * @brief      计算下一个时刻的滤波器输出值
 * @param[in]  p    指向LPFControl实例的指针
 * @param[in]  Input    滤波器输入值
 * @return     经过滤波器后的输出值
 */
int16 IDQ_LPF_Software(LPFControl* p, int16 Input)
{
	int32 km, erk;
	erk = Input - p->PREYk;//Q15格式
	km = p->K * erk;//Q30格式
	km = km >> 15;//Q15格式
	p->Yk = p->PREYk + km;//Q15格式
	p->PREYk = p->Yk;
	return p->Yk;
}


/**
 * @brief      初始化死区补偿
 * @param[in]  DeadCompCurr    启动死区补偿的电流阈值
 */
void DeadTimeCompensationInit(int16 DeadCompCurr)
{
//	IDQ_LPF_Init();
	
	memset(&DeadTimeCompensation, 0, sizeof(DeadTimeCompensationVarible));
	
	DeadTimeCompensation.IsMinLevel = DeadCompCurr;
	if (DeadTimeCompensation.IsMinLevel <= 0)
		DeadTimeCompensation.DeadTimeCompensationStart = 0;
	else
		DeadTimeCompensation.DeadTimeCompensationStart = 1;
}


/**
 * @brief      计算死区补偿的值
 * @param[in]  Theta    当前电角度值
 * @param[in]  Id    当前D轴电流
 * @param[in]  Iq    当前Q轴电流
 */
void DeadTimeCompensationController(int16 Theta, int16 Id, int16 Iq)
{
	int32 MduTmp = 0;
	
	if (DeadTimeCompensation.DeadTimeCompensationStart == 0)
	{
		NFOC_UBECPS = 0;
		NFOC_UALCPS = 0;
		return;
	}
	
//	DeadTimeCompensation.IdLpf = IDQ_LPF_Software(&IdLpf, Id); // Id; // D轴电流低通滤波
//	DeadTimeCompensation.IqLpf = IDQ_LPF_Software(&IqLpf, Iq); // Iq; // Q轴电流低通滤波
//	
//  Cordic计算时间约10us
//	NFOC_XI2 = DeadTimeCompensation.IdLpf;    //Id, cos
//	NFOC_YI2 = DeadTimeCompensation.IqLpf;    //Iq, sin
//	write_csr(ME_COR , 0x04); 
//	while(readbit_csr(ME_COR , 0x04));
//	DeadTimeCompensation.IsAndIdTheta = (NFOC_THETA2 - (0 *_Q15((_PI / 3 / _PI))) - (0*_Q15((_PI / 100 / _PI)))); //(NFOC_THETA2 - (4 * _Q15((_PI/3/_PI))) - (_Q15((_PI / 50 / _PI))));//求出合成电流矢量与D轴的夹角
	

	if(Iq > DeadTimeCompensation.IsMinLevel)
		DeadTimeCompensation.IsAndIdTheta = 16384;
	else if (Iq < - DeadTimeCompensation.IsMinLevel)
		DeadTimeCompensation.IsAndIdTheta = -16384;
	else
		DeadTimeCompensation.IsAndIdTheta = 0;
	
	DeadTimeCompensation.IsAndIalfaTheta = DeadTimeCompensation.IsAndIdTheta + Theta;//求出合成电流矢量与alfa轴的夹角

	if (DeadTimeCompensation.IsAndIdTheta == 0)
	{
		DeadTimeCompensation.UalfaCompValue = 0;
		DeadTimeCompensation.UbeltaCompValue = 0;
	}
	else if((DeadTimeCompensation.IsAndIalfaTheta >= ThetaRange1_1) && (DeadTimeCompensation.IsAndIalfaTheta < ThetaRange1_2))
	{
		DeadTimeCompensation.UalfaCompValue = ValfacomK1;//Q15格式
		DeadTimeCompensation.UbeltaCompValue = VbeltacomK1;//Q15格式	
	}
	else if((DeadTimeCompensation.IsAndIalfaTheta >= ThetaRange2_1) && (DeadTimeCompensation.IsAndIalfaTheta < ThetaRange2_2))
	{
		MduTmp = ValfacomK2 * (DeadTimeCompensation.IsAndIalfaTheta + ValfacomTheta2);//Q30格式
		MduTmp = MduTmp >> 15;//Q15格式	
		DeadTimeCompensation.UalfaCompValue = MduTmp + ValfacomK2_1;//Q15格式
		
		MduTmp = VbeltacomK2 * (DeadTimeCompensation.IsAndIalfaTheta + VbeltacomTheta2);//Q30格式
		DeadTimeCompensation.UbeltaCompValue = MduTmp >> 15;//Q15格式		
	}
	else if((DeadTimeCompensation.IsAndIalfaTheta >= ThetaRange3_1) && (DeadTimeCompensation.IsAndIalfaTheta < ThetaRange3_2))
	{
		DeadTimeCompensation.UalfaCompValue = ValfacomK3;//Q15格式
		DeadTimeCompensation.UbeltaCompValue = VbeltacomK3;//Q15格式
	}
	else if((DeadTimeCompensation.IsAndIalfaTheta >= ThetaRange4_1) && (DeadTimeCompensation.IsAndIalfaTheta < ThetaRange4_2))
	{
		MduTmp = ValfacomK4 * (DeadTimeCompensation.IsAndIalfaTheta + ValfacomTheta4);//Q30格式
		DeadTimeCompensation.UalfaCompValue = MduTmp >> 15;//Q15格式
		DeadTimeCompensation.UbeltaCompValue = VbeltacomK4;//Q15格式
	}
	else if((DeadTimeCompensation.IsAndIalfaTheta >= ThetaRange5_1) && (DeadTimeCompensation.IsAndIalfaTheta < ThetaRange5_2))
	{
		DeadTimeCompensation.UalfaCompValue = ValfacomK5;//Q15格式
		DeadTimeCompensation.UbeltaCompValue = VbeltacomK5;//Q15格式
	}
	else if((DeadTimeCompensation.IsAndIalfaTheta >= ThetaRange6_1) && (DeadTimeCompensation.IsAndIalfaTheta < ThetaRange6_2))
	{
		MduTmp = ValfacomK6 * (DeadTimeCompensation.IsAndIalfaTheta + ValfacomTheta6);//Q30格式
		MduTmp = MduTmp >> 15;//Q15格式	
		DeadTimeCompensation.UalfaCompValue = MduTmp + ValfacomK6_1;//Q15格式
		
		MduTmp = VbeltacomK6 * (DeadTimeCompensation.IsAndIalfaTheta + VbeltacomTheta6);//Q30格式
		DeadTimeCompensation.UbeltaCompValue = MduTmp >> 15;//Q15格式	
	}
	else if((DeadTimeCompensation.IsAndIalfaTheta >= ThetaRange7_1) && (DeadTimeCompensation.IsAndIalfaTheta < ThetaRange7_2))
	{
		DeadTimeCompensation.UalfaCompValue = ValfacomK7;//Q15格式
		DeadTimeCompensation.UbeltaCompValue = VbeltacomK7;//Q15格式	
	}
	else if((DeadTimeCompensation.IsAndIalfaTheta >= ThetaRange8_1) && (DeadTimeCompensation.IsAndIalfaTheta < ThetaRange8_2))
	{
		DeadTimeCompensation.UalfaCompValue = ValfacomK8;//Q15格式
		DeadTimeCompensation.UbeltaCompValue = VbeltacomK8;//Q15格式
	}
	else if((DeadTimeCompensation.IsAndIalfaTheta >= ThetaRange9_1) && (DeadTimeCompensation.IsAndIalfaTheta < ThetaRange9_2))
	{
		MduTmp = ValfacomK9 * (DeadTimeCompensation.IsAndIalfaTheta + ValfacomTheta9);//Q30格式
		MduTmp = MduTmp >> 15;//Q15格式		
		DeadTimeCompensation.UalfaCompValue = MduTmp + ValfacomK9_1;//Q15格式
		
		MduTmp = VbeltacomK9 * (DeadTimeCompensation.IsAndIalfaTheta + VbeltacomTheta9);//Q30格式
		DeadTimeCompensation.UbeltaCompValue = MduTmp >> 15;//Q15格式
	}
	else if((DeadTimeCompensation.IsAndIalfaTheta >= ThetaRange10_1) && (DeadTimeCompensation.IsAndIalfaTheta < ThetaRange10_2))
	{
		DeadTimeCompensation.UalfaCompValue = ValfacomK10;//Q15格式
		DeadTimeCompensation.UbeltaCompValue = VbeltacomK10;//Q15格式
	}
	else if((DeadTimeCompensation.IsAndIalfaTheta >= ThetaRange11_1) && (DeadTimeCompensation.IsAndIalfaTheta < ThetaRange11_2))
	{
		MduTmp = ValfacomK11 * (DeadTimeCompensation.IsAndIalfaTheta + ValfacomTheta11);//Q30格式
		DeadTimeCompensation.UalfaCompValue = MduTmp >> 15;//Q15格式
		
		DeadTimeCompensation.UbeltaCompValue = VbeltacomK11;//Q15格式
	}
	else if((DeadTimeCompensation.IsAndIalfaTheta >= ThetaRange12_1) && (DeadTimeCompensation.IsAndIalfaTheta < ThetaRange12_2))
	{
		DeadTimeCompensation.UalfaCompValue = ValfacomK12;//Q15格式
		DeadTimeCompensation.UbeltaCompValue = VbeltacomK12;//Q15格式	
	}
	else if((DeadTimeCompensation.IsAndIalfaTheta >= ThetaRange13_1) && (DeadTimeCompensation.IsAndIalfaTheta < ThetaRange13_2))
	{
		MduTmp = ValfacomK13 * (DeadTimeCompensation.IsAndIalfaTheta + ValfacomTheta13);//Q30格式
		MduTmp = MduTmp >> 15;//Q15格式	
		DeadTimeCompensation.UalfaCompValue = MduTmp + ValfacomK13_1;//Q15格式
		MduTmp = VbeltacomK13 * (DeadTimeCompensation.IsAndIalfaTheta + VbeltacomTheta13);//Q30格式
		DeadTimeCompensation.UbeltaCompValue = MduTmp >> 15;//Q15格式
	}
	
	NFOC_UBECPS = DeadTimeCompensation.UbeltaCompValue;
	NFOC_UALCPS = DeadTimeCompensation.UalfaCompValue;	
}