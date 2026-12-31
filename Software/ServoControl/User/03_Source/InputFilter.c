/*
 * Copyright (c) 2023-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : InputFilter.c
 * Author        : Summer
 * Date          : 2023-09-20
 * Description   : 输入滤波器 (速度反馈滤波/位置命令滤波)
 *				   位置命令滤波，由软件实现，支持2个滑动平均滤波器(深度256*2byte) + 2个一阶低通滤波器
 *				   速度反馈滤波，由硬件实现，支持1个滑动平均滤波器(深度256*2byte) + 2个一阶低通滤波器
 * Record        :
 * V1.0, 2023-09-20, Summer: Created file
 */



/********************************************************************************
* Header Definition
********************************************************************************/
#include <Myproject.h>

/********************************************************************************
* Macro & Structure Definition
*******************************************************************************/

/********************************************************************************
* Internal Routine Prototypes
********************************************************************************/
#if FUNC_INPUTFILT_ENABLED
InputFilterTypedef InFilt1PosRef __attribute__((section(".pram.data.InFilt1PosRef"))) = { 0 };

#if FUNC_DUALFILT_POSREF
InputFilterTypedef InFilt2PosRef __attribute__((section(".pram.data.InFilt2PosRef"))) = { 0 };
#endif //#if FUNC_DUALFILT_POSREF
#endif // #if FUNC_INPUTFILT_ENABLED

HardInputFilterTypedef HardInFilt1VelFeb = { 0 };
HardInputFilterTypedef HardInFilt2VelFeb = { 0 };


/**
 * @brief      速度反馈滤波/位置命令滤波初始化
 */
void InputFilter_Init(void)
{
#if FUNC_INPUTFILT_ENABLED
	// 位置命令滤波器1初始化		
	InputPosFilter_Init(&InFilt1PosRef, INF1POSREF);
	
#if FUNC_DUALFILT_POSREF
	// 位置命令滤波器2初始化	
	InputPosFilter_Init(&InFilt2PosRef, INF2POSREF);
#endif //#if FUNC_DUALFILT_POSREF
#endif // #if FUNC_INPUTFILT_ENABLED

	// 速度反馈滤波器1初始化
	HardVelFilter_Init(&HardInFilt1VelFeb, INF1VELFEB);
	
	// 速度反馈滤波器2初始化
	HardVelFilter_Init(&HardInFilt2VelFeb, INF2VELFEB);
}

/**
 * @brief      复位位置命令滤波器
 */
void InputFilter_Rst(void)
{
#if FUNC_INPUTFILT_ENABLED
	InputFilter_Clr(&InFilt1PosRef);
	
#if FUNC_DUALFILT_POSREF
	InputFilter_Clr(&InFilt2PosRef);
#endif // #if FUNC_DUALFILT_POSREF
#endif // #if FUNC_INPUTFILT_ENABLED
}

/**
 * @brief      位置命令滤波器初始化
 * @param[in]  p    指向InputFilterTypedef类型的实例指针
 * @param[in]  Num    位置命令滤波器编号，不同编号需从不同寄存器加载参数
 */
void InputPosFilter_Init(InputFilterTypedef* p, uint8 Num)
{
	uint8 BaseNum = Num << 1;
	uint16 Temp = 0;

	// INFILTCTRL: bit0 - bit1：位置指令滤波器1的类型；bit2 - bit3：位置指令滤波器2的类型；
	// 0 - No Filter; 1 -一阶低通滤波器; 2 -滑动平均滤波器
	Temp = (usSRegHoldBuf[INFILTCTRL] >> BaseNum) & 0x03;
	
	if (p->Mode != Temp)
	{
		p->Mode = Temp;
		InputFilter_Clr(p);
	}
	
	if (p->Mode == INPUTFILTER_LPF) // 1st low pass filter
	{
		Temp = usSRegHoldBuf[INFILT1LPFK + BaseNum];
		
		if (p->LowFilterFreq != Temp)
		{
			p->LowFilterFreq = Temp;
			p->LowFilter = PosLowPassFilt_Init(p->LowFilterMem, p->LowFilterFreq, PROFILE_FREQUENCY * 10);
		}
	}
	else if (p->Mode == INPUTFILTER_AVF) // Moving average filter
	{
		Temp = usSRegHoldBuf[INFILT1AVG + BaseNum];
		if (p->AvgFiltSize != Temp)
		{
			p->AvgFiltSize = Temp;
			p->AvgFilter = AvgFilt_Init(p->AvgFilterMem, p->AvgFiltSize);
		}
	}
}


/**
 * @brief      位置命令滤波器进行滤波计算
 * @param[in]  indata    位置命令滤波器输入值，若输入值超出[-32768,32767] 滑动平均滤波器会溢出；
 * @param[in]  p    指向InputFilterTypedef类型的实例指针
 */
int32 InputPosFilter_realize(int32 indata, InputFilterTypedef* p)
{
	if (p->Mode == INPUTFILTER_NOFILT) // No Filter
	{
		p->OutData = indata;
	}
	else if(p->Mode == INPUTFILTER_LPF) // 1st low pass filter
	{
		p->OutData = PosLowPassFilt_realize(p->LowFilter, indata);
	}
	else // if (p->Mode == INPUTFILTER_AVF) // Moving average filter
	{	
		p->OutData = AvgFilt_realize(p->AvgFilter, indata);
	}
	
	return p->OutData;
}


/**
 * @brief      复位位置命令滤波器
 * @param[in]  p    指向InputFilterTypedef类型的实例指针
 */
void InputFilter_Clr(InputFilterTypedef* p)
{	
	/* 1st low pass filter */
	PosLowPassFilt_Clr(p->LowFilter);

	/* Moving average filter */
	AvgFilt_Clr(p->AvgFilter);
}

/**
 * @brief      速度反馈滤波器初始化，支持1个滑动平均滤波器(深度256*2byte) + 2个一阶低通滤波器
 * @param[in]  p    指向HardInputFilterTypedef类型的实例指针
 * @param[in]  Num    速度反馈滤波器编号，不同编号需从不同寄存器加载参数
 */
void HardVelFilter_Init(HardInputFilterTypedef* p, uint8 Num)
{
	uint8 BaseNum = Num << 1;
	uint16 Temp = 0;
	int64 Num1 = 0;
	int64 Den1 = 0;
	int32 fs;
	int16 Ka;
	bool bTmp;
	
	// INFILTCTRL: bit4 - bit5：速度反馈滤波器1的类型；bit6 - bit7：速度反馈滤波器2的类型；
	// 0 - No Filter; 1 -一阶低通滤波器; 2 -滑动平均滤波器
	Temp = (usSRegHoldBuf[INFILTCTRL] >> BaseNum) & 0x03;

#if (HARDWARE_VERSION == HARDWARE_LOWVOL_SERVO_SWITCH)
	if (Temp == INPUTFILTER_LPF)
		Temp = 0; // FU7381 无 SLF1/SLF2 系数寄存器
#endif

	if (p->Mode != Temp)
	{
		p->Mode = Temp;
		
		if (Num == INF1VELFEB)
		{
			if (p->Mode == INPUTFILTER_LPF)
			{
				set_csr(DRV1_FCR4, SLF1_EN);
				clr_csr(DRV1_FCR4, SMF_EN);
			}
			else if (p->Mode == INPUTFILTER_AVF)
			{
				clr_csr(DRV1_FCR4, SLF1_EN);
				set_csr(DRV1_FCR4, SMF_EN);
			}
			else
			{
				clr_csr(DRV1_FCR4, SLF1_EN);
				clr_csr(DRV1_FCR4, SMF_EN);
			}
		}
		else // if(Num == INF2VELFEB)
		{
			if (p->Mode == INPUTFILTER_LPF)
			{
				set_csr(DRV1_FCR4, SLF2_EN);
			}
			else
			{
				clr_csr(DRV1_FCR4, SLF2_EN);
			}
		}
		
		HardVelFilter_Clr(p);
	}

	if (p->Mode == INPUTFILTER_LPF) // 1st low pass filter
	{
		Temp = usSRegHoldBuf[INFILT1LPFK + BaseNum];

		if (p->LpfK != Temp)
		{
			p->LpfK = Temp;
			fs = (int32) VELFEB_FREQUENCY * 1000;

			Num1 = (int64)2 * pi_Q15 * (int32)p->LpfK;
			Den1 = ((int64)fs * 10) << INLPF_Q_SHIFT;
			Ka = (Num1 << 15) / (Num1 + Den1);
			(void)Ka;
			
			if (Num == INF1VELFEB)
			{
				bTmp = false;
				if (readbit_csr(DRV1_FCR4, SLF1_EN))
				{
					bTmp = true;
					while (readbit_csr(DRV1_FCR4, SF_CAL)) {};
					clr_csr(DRV1_FCR4, SLF1_EN);
				}
#if (HARDWARE_VERSION != HARDWARE_LOWVOL_SERVO_SWITCH)
				NFOC_SLF1K = Ka;
				NFOC_SLFLT1 = 0;
				NFOC_SLF1IN = 0;
#endif
				if (bTmp) set_csr(DRV1_FCR4, SLF1_EN);
			}
			else 
			{
				bTmp = false;
				if (readbit_csr(DRV1_FCR4, SLF2_EN))
				{
					bTmp = true;
					while (readbit_csr(DRV1_FCR4, SF_CAL)) {};
					clr_csr(DRV1_FCR4, SLF2_EN);
				}
#if (HARDWARE_VERSION != HARDWARE_LOWVOL_SERVO_SWITCH)
				NFOC_SLF2K = Ka;
				NFOC_SLFLT2 = 0;
				NFOC_SLF2IN = 0;
#endif
				if (bTmp) set_csr(DRV1_FCR4, SLF2_EN);
			}
		}
	}
	else if (p->Mode == INPUTFILTER_AVF && Num == INF1VELFEB) // Moving average filter
	{
		Temp = usSRegHoldBuf[INFILT3AVG];
		p->FiltSize = NFOC_SMFSIZE;
		if (p->FiltSize != Temp)
//		if ((uint8)NFOC_SMFSIZE != (uint8)Temp)
		{
			if (Temp > MAX_INFILT_RANK)
			{
				Temp = MAX_INFILT_RANK;
			}
			
			bTmp = false;
			if (readbit_csr(DRV1_FCR4, SMF_EN))
			{
				bTmp = true;
				while (readbit_csr(DRV1_FCR4, SF_CAL)) {};
				clr_csr(DRV1_FCR4, SMF_EN);
			}
			memset((void *)&NFOC_SMFPNT, 0, 262 * 2);
			NFOC_SMFSIZE = Temp;
			if (bTmp) set_csr(DRV1_FCR4, SMF_EN);
		}
	}
	
}


/**
 * @brief      复位速度反馈滤波器
 * @param[in]  p    指向HardInputFilterTypedef类型的实例指针
 */
void HardVelFilter_Clr(HardInputFilterTypedef* p)
{
	bool bTmp;

	while (readbit_csr(DRV1_FCR4, SF_CAL)) {};

	bTmp = false;
	if (readbit_csr(DRV1_FCR4, SMF_EN))
	{
		bTmp = true;
		clr_csr(DRV1_FCR4, SMF_EN);
	}
	memset((void *)&NFOC_SMFPNT, 0, 262 *2);
	if (bTmp) set_csr(DRV1_FCR4, SMF_EN);


#if (HARDWARE_VERSION != HARDWARE_LOWVOL_SERVO_SWITCH)
	bTmp = false;
	if (readbit_csr(DRV1_FCR4, SLF1_EN))
	{
		bTmp = true;
		clr_csr(DRV1_FCR4, SLF1_EN);
	}
	NFOC_SLFLT1 = 0;
	NFOC_SLF1IN = 0;
	if (bTmp) set_csr(DRV1_FCR4, SLF1_EN);
#endif


#if (HARDWARE_VERSION != HARDWARE_LOWVOL_SERVO_SWITCH)
	bTmp = false;
	if (readbit_csr(DRV1_FCR4, SLF2_EN))
	{
		bTmp = true;
		clr_csr(DRV1_FCR4, SLF2_EN);
	}
	NFOC_SLFLT2 = 0;
	NFOC_SLF2IN = 0;
	if (bTmp) set_csr(DRV1_FCR4, SLF2_EN);
#endif
}
/********************************* END OF FILE *********************************/