/*
 * Copyright (c) 2023-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : NTF.c
 * Author        : wynn.wang
 * Date          : 2023-08-11
 * Description   : 末端抖动抑制
 *
 * Record        :
 * V1.0, 2023-08-11, wynn.wang: Created file
 */



/********************************************************************************
* Header Definition
********************************************************************************/
#include "NTF.h"


#define NTF_Q2_SHIFT                   (15)
#define NTF_Q2TO1_SHIFT                (NTF_Q2_SHIFT + NTF_Q2_SHIFT - NTF_Q1_SHIFT)
#define NTF_TOQ1_SHIFT1                (10 + 20 - NTF_Q1_SHIFT)
#define NTF_TOQ1_SHIFT2                (20 + 20 - NTF_Q1_SHIFT)
#define NTF_TANTOQ20_SHIFT             (5)
#define LENGTHMAX                      (200)

typedef struct
{
	int32 Input[3];                //保存输入参数
	int32 Output[3];               //保存输出参数
	int64 OutRmn[4];               //输出余数处理

	int32 SumInput;                //指令输入总和
	int32 SumOutput;               //指令输出总和
	int32 DeltaPosRef;             //指令输入输出差

	VibrationCfgTypedef* pCfg;

#if FUNC_NTF_MODE > 1
	uint16 Length[2];
	uint16 Cnt[2];
	uint8 FullFlag;
	int16 RefLatch[LENGTHMAX];
	int16 RefLatchShort[LENGTHMAX >> 1];
#endif

} VibrationTypedef;

/********************************************************************************
* Macro & Structure Definition
*******************************************************************************/
VibrationTypedef AntiVib1;

#if FUNC_NTF_MODE == 1
VibrationTypedef AntiVib2;
#endif

/********************************************************************************
* Internal Routine Prototypes
********************************************************************************/
void NTF_Init(VibrationCfgTypedef* cfg);
void AntiVib_Clr(VibrationTypedef* p);
void AntiVib_Init(VibrationTypedef* p, VibrationCfgTypedef* cfg);
int32 AntiVib_realize(int32 PosRef, VibrationTypedef* p);
int32 AntiVib1_realize(int32 PosRef, VibrationTypedef* p);
int32 AntiVib2_realize(int32 PosRef, VibrationTypedef* p);
int32 AntiVib3_realize(int32 PosRef, VibrationTypedef* p);
int32 NTF_realize(int32 PosRef);
void NTF_Rst(void);


/**
 * @brief      初始化振动抑制
 * @param[in]  cfg    配置参数
 */
void NTF_Init(VibrationCfgTypedef *cfg)
{
	//NTF1初始化
	AntiVib_Init(&AntiVib1, cfg);

#if FUNC_NTF_MODE == 1
	//NTF2初始化
	AntiVib_Init(&AntiVib2, cfg + 1);
#endif	
}


/**
 * @brief      初始化振动抑制，下位机计算抑制滤波系数
 * @param[in]  p    指向VibrationTypedef实例的指针
 * @param[in]  cfg    配置参数
 */
void AntiVib_Init_Cal(VibrationTypedef* p, VibrationCfgTypedef* cfg)
{
	int16 Theta[2] = {0};
	int32 TanValue[2] = {0};
	int32 DiffQ = 0;
	int32 GMDiffQ = 0;
	int32 DenNotchFreq;            //分母部分中心频率
	int32 NumSigma;		           //陷波器分子阻尼比
	int32 DenSigma;                //陷波器分母阻尼比
	int64 NumCoff;                 //分子分母系数比（分子部分）
	int64 DenCoff;				   //分子分母系数比（分母部分）
	int64 Coff;
	int64 Temp0;
	int64 Temp1;
	int64 Temp2;
	
	p->pCfg = cfg;
	if(p->pCfg->Mode == NTF_MODE_ONE)
	{
		DenNotchFreq = (int32)p->pCfg->NotchFreq * 12 / 10;  // 单位0.1Hz
		DenSigma = cfg->NotchSharp; // 单位0.01
		NumSigma = cfg->NotchGain;  // 单位Rad*10-3/Nm
		
		DiffQ = (1L << 10) * 100 / DenSigma; // 单位0.01,Q10
		GMDiffQ = DiffQ / NumSigma; // 单位0.01,Q10

		Theta[0] = (p->pCfg->NotchFreq << NTF_Q2_SHIFT) / p->pCfg->SampFreq; // f1/fs*32768
		Theta[1] = (DenNotchFreq << NTF_Q2_SHIFT) / p->pCfg->SampFreq; // f2/fs*32768

		TanValue[0] = TanCalc(Theta[0]) << NTF_TANTOQ20_SHIFT; //Q20
		TanValue[1] = TanCalc(Theta[1]) << NTF_TANTOQ20_SHIFT; //Q20
		
	    NumCoff = (int64)TanValue[1] * TanValue[1]; //Q40
	    DenCoff = (int64)TanValue[0] * TanValue[0]; //Q40
	    Coff = (NumCoff << NTF_Q2_SHIFT) / DenCoff; //Q15
	    
	    
	    Temp0 = 1L << NTF_Q1_SHIFT;
	    Temp1 = (2L * GMDiffQ * (int64)TanValue[0]) >> NTF_TOQ1_SHIFT1;
	    Temp2 = DenCoff >> NTF_TOQ1_SHIFT2;
	    	
	    p->pCfg->NumCoeff[0] = Temp0 + Temp1 + Temp2; // Q23
	    p->pCfg->NumCoeff[1] = (Temp2 - Temp0) << 1; // Q23
	    p->pCfg->NumCoeff[2] = Temp0 - Temp1 + Temp2; // Q23

	    Temp1 = (2L * DiffQ * (int64)TanValue[1]) >> NTF_TOQ1_SHIFT1;
	    Temp2 = NumCoff >> NTF_TOQ1_SHIFT2;
	    
	    p->pCfg->DenCoeff[0] = Temp0 + Temp1 + Temp2; // Q23
	    p->pCfg->DenCoeff[1] =(Temp2 - Temp0) << 1; // Q23
	    p->pCfg->DenCoeff[2] = Temp0 - Temp1 + Temp2; // Q23


	    p->pCfg->NumCoeff[0] = (p->pCfg->NumCoeff[0] * Coff) >> NTF_Q2_SHIFT; // Q23
	    p->pCfg->NumCoeff[1] = (p->pCfg->NumCoeff[1] * Coff) >> NTF_Q2_SHIFT; // Q23
	    p->pCfg->NumCoeff[2] = (p->pCfg->NumCoeff[2] * Coff) >> NTF_Q2_SHIFT; // Q23

	    p->pCfg->NumCoeff[0] = (p->pCfg->NumCoeff[0] << NTF_Q1_SHIFT) / p->pCfg->DenCoeff[0]; // Q23
	    p->pCfg->NumCoeff[1] = (p->pCfg->NumCoeff[1] << NTF_Q1_SHIFT) / p->pCfg->DenCoeff[0]; // Q23
	    p->pCfg->NumCoeff[2] = (p->pCfg->NumCoeff[2] << NTF_Q1_SHIFT) / p->pCfg->DenCoeff[0]; // Q23
	    p->pCfg->DenCoeff[1] = (p->pCfg->DenCoeff[1] << NTF_Q1_SHIFT) / p->pCfg->DenCoeff[0]; // Q23
	    p->pCfg->DenCoeff[0] = Temp0; // Q23
	    p->pCfg->DenCoeff[2] = p->pCfg->NumCoeff[0] + p->pCfg->NumCoeff[1] + p->pCfg->NumCoeff[2] \
	    						- p->pCfg->DenCoeff[0] - p->pCfg->DenCoeff[1]; // Q23
	}
#if FUNC_NTF_MODE > 1
	else if (p->pCfg->Mode == NTF_MODE_TWO)
	{
		p->Length[0] = (uint16)(p->pCfg->SampFreq / p->pCfg->NotchFreq) >> 1;

		if (p->Length[0] > LENGTHMAX) p->Length[0] = LENGTHMAX;

	}
	else if (p->pCfg->Mode == NTF_MODE_THREE)
	{
		p->Length[0] = (uint16)(p->pCfg->SampFreq / p->pCfg->NotchFreq) >> 1;
		p->Length[1] = (uint16)(p->pCfg->SampFreq / p->pCfg->NotchFreq);

		if (p->Length[0] > LENGTHMAX) p->Length[0] = LENGTHMAX;
		if (p->Length[1] > LENGTHMAX) p->Length[1] = LENGTHMAX;	
		
	}
#endif
	else
	{
		AntiVib_Clr(p);
	}
	
}


/**
 * @brief      初始化振动抑制，上位机计算抑制滤波系数
 * @param[in]  p    指向VibrationTypedef实例的指针
 * @param[in]  cfg    配置参数
 */
void AntiVib_Init(VibrationTypedef * p, VibrationCfgTypedef* cfg)
{
	p->pCfg = cfg;
	if (p->pCfg->Mode == NTF_MODE_ONE)
	{
	}
#if FUNC_NTF_MODE > 1
	else if (p->pCfg->Mode == NTF_MODE_TWO)
	{
		p->Length[0] = (uint16)(p->pCfg->SampFreq / p->pCfg->NotchFreq) >> 1;

		if (p->Length[0] > LENGTHMAX)  p->Length[0] = LENGTHMAX;	
	}
	else if (p->pCfg->Mode == NTF_MODE_THREE)
	{
		p->Length[0] = (uint16)(p->pCfg->SampFreq / p->pCfg->NotchFreq) >> 1;
		p->Length[1] = (uint16)(p->pCfg->SampFreq / p->pCfg->NotchFreq);

		if (p->Length[0] > LENGTHMAX)  p->Length[0] = LENGTHMAX;
		if (p->Length[1] > LENGTHMAX)  p->Length[1] = LENGTHMAX;		
	}
#endif
	else
	{
		AntiVib_Clr(p);
	}
}


/**
 * @brief      复位振动抑制
 */
void NTF_Rst(void)
{
	AntiVib_Clr(&AntiVib1);
	
#if FUNC_NTF_MODE == 1
	AntiVib_Clr(&AntiVib2);
#endif
}


/**
 * @brief      位置指令增量经过振动抑制处理计算
 * @param[in]  PosRef    位置指令增量
 * @return     经过振动抑制处理后的位置指令增量
 */
int32 NTF_realize(int32 PosRef)
{
	//末端抖动抑制1
	PosRef = AntiVib_realize(PosRef, &AntiVib1);

#if FUNC_NTF_MODE == 1
	//末端抖动抑制2
	PosRef = AntiVib_realize(PosRef, &AntiVib2);
#endif
	
	return PosRef;
}


/**
 * @brief      位置指令增量经过单个振动抑制处理
 * @param[in]  PosRef    位置指令增量
 * @param[in]  p    指向VibrationTypedef实例的指针
 * @return     经过振动抑制处理后的位置指令增量
 */
int32 AntiVib_realize(int32 PosRef, VibrationTypedef* p)
{
	if (p->pCfg->Mode == NTF_MODE_ONE)
	{
		PosRef = AntiVib1_realize(PosRef, p);
	}
#if FUNC_NTF_MODE > 1
	else if (p->pCfg->Mode == NTF_MODE_TWO)
	{
		PosRef = AntiVib2_realize(PosRef, p);
	}
	else if (p->pCfg->Mode == NTF_MODE_THREE)
	{
		PosRef = AntiVib3_realize(PosRef, p);
	}
#endif
	else
	{
		AntiVib_Clr(p);
	}

	return PosRef;
}

/**
 * @brief      位置指令增量经过振动抑制方法1处理
 * @param[in]  PosRef    位置指令增量
 * @param[in]  p    指向VibrationTypedef实例的指针
 * @return     经过振动抑制处理后的位置指令增量
 */
int32 AntiVib1_realize(int32 PosRef, VibrationTypedef* p)
{
	int64 Temp_Q = 0;
	int64 Temp1_Q = 0;
	int64 Temp2_Q = 0;
	
	//接收当前周期的位置指令
	p->Input[0] = PosRef;
	
	if ((p->pCfg->NotchFreq << 1) >= p->pCfg->SampFreq)
	{
		p->Output[0] = p->Input[0];
	}
	else
	{
		Temp_Q = ((int64)p->pCfg->NumCoeff[0] * (int64)p->Input[0]) + ((int64)p->pCfg->NumCoeff[1] * (int64)p->Input[1]) 
			+ ((int64)p->pCfg->NumCoeff[2] * (int64)p->Input[2]);

        //上一周期的余数计算
		Temp1_Q = ((int64)p->pCfg->DenCoeff[1] * p->OutRmn[0] + p->OutRmn[2]) >> NTF_Q1_SHIFT;
		
		p->OutRmn[2] =(int64)p->pCfg->DenCoeff[1] * p->OutRmn[0] - (Temp1_Q << NTF_Q1_SHIFT);
		
		Temp_Q = Temp_Q - ((int64)p->pCfg->DenCoeff[1] * (int64)p->Output[1]) - Temp1_Q;
		
        //上上周期的余数计算
		Temp2_Q = ((int64)p->pCfg->DenCoeff[2] * p->OutRmn[1] + p->OutRmn[3]) >> NTF_Q1_SHIFT;
		
		p->OutRmn[3] =(int64)p->pCfg->DenCoeff[2] * p->OutRmn[1] - (Temp2_Q << NTF_Q1_SHIFT);
		
		Temp_Q = Temp_Q - ((int64)p->pCfg->DenCoeff[2] * (int64)p->Output[2]) - Temp2_Q;
		
		if (Temp_Q > 0)
		{
			p->Output[0] = (Temp_Q + (1L << (NTF_Q1_SHIFT - 1))) >> NTF_Q1_SHIFT;
		}
		else
		{
			p->Output[0] = -(((0 - Temp_Q) + (1L << (NTF_Q1_SHIFT - 1))) >> NTF_Q1_SHIFT);
		}

		p->OutRmn[1] = p->OutRmn[0];
		p->OutRmn[0] = Temp_Q - ((int64)p->Output[0] << NTF_Q1_SHIFT);

		//输入输出锁存
		p->Input[2] = p->Input[1];
		p->Input[1] = p->Input[0];

		p->Output[2] = p->Output[1];
		p->Output[1] = p->Output[0];

		if (p->Input[0] == 0)
		{
			if (ABS(p->Output[0]) > ABS(p->DeltaPosRef))
			{
				p->Output[0] = p->DeltaPosRef;
				p->Input[1] = 0;
				p->Input[2] = 0;
				p->Output[1] = 0;
				p->Output[2] = 0;
				p->OutRmn[0] = 0;
				p->OutRmn[1] = 0;
				p->OutRmn[2] = 0;
				p->OutRmn[3] = 0;
			}
			else if ((p->Output[0] == 0) && (p->DeltaPosRef != 0))
			{
				p->Output[0] = p->DeltaPosRef;
				p->Input[1] = 0;
				p->Input[2] = 0;
				p->Output[1] = 0;
				p->Output[2] = 0;
				p->OutRmn[0] = 0;
				p->OutRmn[1] = 0;
				p->OutRmn[2] = 0;
				p->OutRmn[3] = 0;
			}
		}

		p->SumInput += p->Input[0];
		p->SumOutput += p->Output[0];
		p->DeltaPosRef = p->SumInput - p->SumOutput;

	}
		
	return p->Output[0];
}
#if FUNC_NTF_MODE > 1
/**
 * @brief      位置指令增量经过振动抑制方法2处理
 * @param[in]  PosRef    位置指令增量
 * @param[in]  p    指向VibrationTypedef实例的指针
 * @return     经过振动抑制处理后的位置指令增量
 */
int32 AntiVib2_realize(int32 PosRef, VibrationTypedef* p)
{
	p->Input[0] = PosRef; 

	if (p->Input[0] < 0)
	{
		p->Input[0] = (int32)(-((-p->Input[0]) >> 1));
	}
	else
	{
		p->Input[0] = (int32)(p->Input[0] >> 1);
	}

	if (p->FullFlag == 0)
	{
		p->Output[0] = p->Input[0];
	}
	else
	{
		p->Output[0] = p->Input[0] + p->RefLatch[p->Cnt[0]];
	}

	p->RefLatch[p->Cnt[0]] = PosRef - p->Input[0];

	if (++p->Cnt[0] >= p->Length[0])
	{
		p->Cnt[0] = 0;
		p->FullFlag = 1;
	}

	if ((p->Output[0] == 0) && (p->DeltaPosRef != 0))
	{
		p->Output[0] = p->DeltaPosRef;
	}

	p->SumInput += PosRef;
	p->SumOutput += p->Output[0];
	p->DeltaPosRef = p->SumInput - p->SumOutput;
	
	

	return p->Output[0];
}

/**
 * @brief      位置指令增量经过振动抑制方法3处理
 * @param[in]  PosRef    位置指令增量
 * @param[in]  p    指向VibrationTypedef实例的指针
 * @return     经过振动抑制处理后的位置指令增量
 */
int32 AntiVib3_realize(int32 PosRef, VibrationTypedef* p)
{
	
	if (PosRef < 0)
	{
		p->Input[0] = (int32)(-((-PosRef) >> 2));
	}
	else
	{
		p->Input[0] = (int32)(PosRef >> 2);
	}

	if (p->FullFlag == 0)
	{		
		p->Input[1] = 0;
		
		p->Input[2] = 0;
	}
	else if (p->FullFlag == 1)
	{

		if (p->RefLatchShort[p->Cnt[0]] < 0)
		{
			p->Input[1] = (int32)(-((-p->RefLatchShort[p->Cnt[0]]) >> 1));
		}
		else
		{
			p->Input[1] = (int32)(p->RefLatchShort[p->Cnt[0]] >> 1);
		}

		p->Input[2] = 0;
	}
	else
	{
		if (p->RefLatchShort[p->Cnt[0]] < 0)
		{
			p->Input[1] = (int32)(-((-p->RefLatchShort[p->Cnt[0]]) >> 1));
		}
		else
		{
			p->Input[1] = (int32)(p->RefLatchShort[p->Cnt[0]] >> 1);
		}

		if (p->RefLatch[p->Cnt[1]] < 0)
		{
			p->Input[2] = (int32)p->RefLatch[p->Cnt[1]] - (int32)(-((-p->RefLatch[p->Cnt[1]]) >> 1)) - (int32)(-((-p->RefLatch[p->Cnt[1]]) >> 2));
		}
		else
		{
			p->Input[2] = (int32)p->RefLatch[p->Cnt[1]] - (int32)(p->RefLatch[p->Cnt[1]] >> 1) - (int32)(p->RefLatch[p->Cnt[1]] >> 2);
		}

	}

	p->RefLatch[p->Cnt[1]] = PosRef;
	p->RefLatchShort[p->Cnt[0]] = PosRef;

	if (++p->Cnt[0] >= p->Length[0])
	{
		p->Cnt[0] = 0;
		p->FullFlag |= 0x01;
	}
	
	if (++p->Cnt[1] >= p->Length[1])
	{
		p->Cnt[1] = 0;
		p->FullFlag |= 0x02;
	}

	p->Output[0] = p->Input[0] + p->Input[1] + p->Input[2];
	
	if ((p->Output[0] == 0) && (p->DeltaPosRef != 0))
	{
		p->Output[0] = p->DeltaPosRef;
	}

	p->SumInput += PosRef;
	p->SumOutput += p->Output[0];
	p->DeltaPosRef = p->SumInput - p->SumOutput;

	return p->Output[0];
}
#endif

/**
 * @brief      复位振动抑制
 * @param[in]  p    指向VibrationTypedef实例的指针
 */
void AntiVib_Clr(VibrationTypedef* p)
{	
	p->pCfg->Mode = 0;
	p->Input[1] = 0;
	p->Input[2] = 0;

	p->Output[1] = 0;
	p->Output[2] = 0;
	p->OutRmn[0] = 0;
	p->OutRmn[1] = 0;
	p->OutRmn[2] = 0;
	p->OutRmn[3] = 0;
	p->DeltaPosRef = 0;
	p->SumInput = 0;
	p->SumOutput = 0;

#if FUNC_NTF_MODE > 1
	memset(p->RefLatch, 0, LENGTHMAX);
//	memset(p->RefLatchShort, 0, LENGTHMAX);
	p->Cnt[0] = 0;
	p->Cnt[1] = 0;
	p->FullFlag = 0;
#endif
}
/********************************* END OF FILE *********************************/