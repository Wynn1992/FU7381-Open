/*
 * Copyright (c) 2023-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : Filter.c
 * Author        : wynn.wang
 * Date          : 2023-08-11
 * Description   : 通用滤波器
 *
 * Record        :
 * V1.0, 2023-08-11, wynn.wang: Created file
 */


/********************************************************************************
 * Header Definition
 ********************************************************************************/
#include "Filter.h"

/********************************************************************************
 * Macro & Structure Definition
 *******************************************************************************/
#define Coef_RANK							(16)
#define MAX_RANK							(4)
#define MAX_SIZE							(1 << MAX_RANK)


struct LowPassFiltTypedef_t
{
	int32 Num[2];
	int32 Den[2];
	int32 OutRmn;                  // 低通滤波器的余数处理
	int32 Input[2];                // 低通滤波器的输入及锁存
	int32 Output[2];               // 低通滤波器的输出及锁存
	int32 SampFreq;                // 低通滤波器的采样频率
	int32 Freq;                    // 低通滤波器的截止频率

};

struct PosLowPassFiltTypedef_t
{
	int64 OutDataQ;
	int64 TempRmn;
	int32 OutRmnLPF;               //输出余数处理
	int32 Ka;

	int32 SampFreq;                // 低通滤波器的采样频率, 0.1 Hz
	int32 Freq;                    // 低通滤波器的截止频率, 0.1 Hz
	int32 OutData;                 //输出结果

};

struct AvgFiltTypedef_t
{
	int32 Sum32;
	int32 OutRmnAVF;
	uint16 FiltSize;
	uint16 Pointer;
	int16 OutData;                 // 均值滤波器的输出
	int16 Array[MAX_SIZE];

} ;

/********************************************************************************
 * Internal Routine Prototypes
 ********************************************************************************/
LowPassFiltTypedef* LowPassFilt_Init(void* memory_buffer, int32 freq, int32 sampFreq);
int32 LowPassFilt_realize(LowPassFiltTypedef* p, int32 Input);
void LowPassFilt_Clr(LowPassFiltTypedef* p);
PosLowPassFiltTypedef* PosLowPassFilt_Init(void* memory_buffer, int32 freq, int32 sampFreq);
int32 PosLowPassFilt_realize(PosLowPassFiltTypedef* p, int32 Input);
void PosLowPassFilt_Clr(PosLowPassFiltTypedef* p);
AvgFiltTypedef* AvgFilt_Init(void* memory_buffer, uint16 filtSize);
int16 AvgFilt_realize(AvgFiltTypedef* p, int16 Input);
void AvgFilt_Clr(AvgFiltTypedef* p);


/**
 * @brief      初始化低通滤波器. H(Z) = (b0+b1*Z^-1)/(1+a1*Z^-1) a1 = K-1/K+1     b1 = K/K+1     b0 = K/K+1 K = tan(fc*pi/fs)
 * @param[in]  memory_buffer    外部预先分配的LowPassFiltTypedef大小内存
 * @param[in]  freq    滤波器截止频率
 * @param[in]  sampFreq    滤波器更新频率
 * @return     指向已配置完成的 LowPassFiltTypedef 实例的指针
 */
LowPassFiltTypedef* LowPassFilt_Init(void * memory_buffer, int32 freq, int32 sampFreq)
{
	int32 Theta_Q = 0;
	int64 K = 0;
	int64 TanValue = 0;
	
	LowPassFiltTypedef* p = memory_buffer;
	p->Freq = freq;
	p->SampFreq = sampFreq;

	Theta_Q = (int32)p->Freq;
	Theta_Q = (Theta_Q << 15) / p->SampFreq;
	TanValue = TanCalc(Theta_Q); //Q15
	K = 1 << (Coef_RANK - 1);
	K = (((int64)(K - TanValue)) << Coef_RANK) / (K + TanValue);

	if ((p->Freq << 1) < p->SampFreq) //只有在截止频率比采样频率小一半时才起作用
	{
		p->Num[0] = ((1 << Coef_RANK) - K) >> 1;          //得到一阶和二阶滤波器系数
		p->Num[1] = ((1 << Coef_RANK) - K) - p->Num[0];
		p->Den[0] = (1 << Coef_RANK);
		p->Den[1] = -K;
	}
	else
	{
		p->Num[0] = 1 << Coef_RANK;
		p->Num[1] = 0;
		p->Den[0] = 1 << Coef_RANK;
		p->Den[1] = 0;
	}

	LowPassFilt_Clr(p);
	
	return p;
}

/**
 * @brief      计算下一个时刻的滤波器输出值，固定时间间隔调用该函数 y(n) = b0 * x(n) + b1 * x(n-1) - a1 * y(n-1)
 * @param[in]  p    LowPassFilt_Init 成功返回的低通滤波器实例指针
 * @param[in]  Input    滤波器输入值x(n)
 * @return     滤波器输出值y(n)
 */
int32 LowPassFilt_realize(LowPassFiltTypedef* p, int32 Input)
{
	int64 Temp = 0;

	p->Input[0] = Input;

	if (((p->Freq << 1) >= p->SampFreq) 
		|| (p->Freq == 0))
	{
		p->Output[0] = p->Input[0];
	}
	else
	{
		Temp = ((int64)p->Num[0] * p->Input[0]) + ((int64)p->Num[1] * p->Input[1]) - ((int64)p->Den[1] * p->Output[1]) + p->OutRmn;

		if (Temp < 0)
		{
			p->Output[0] = (int32)(-((-Temp) >> Coef_RANK));
		}
		else
		{
			p->Output[0] = (int32)(Temp >> Coef_RANK);
		}
		p->OutRmn = Temp - ((int64)p->Output[0] << Coef_RANK);

		p->Output[1] = p->Output[0];           //保存本周期的输出
		p->Input[1] = p->Input[0];             //保存本周期的输入
	}
	
	return p->Output[0];
}


/**
 * @brief      复位滤波器
 * @param[in]  p    LowPassFilt_Init 成功返回的低通滤波器实例指针
 */
void LowPassFilt_Clr(LowPassFiltTypedef* p)
{
	p->Input[0] = 0;
	p->Input[1] = 0;
	p->Output[0] = 0;
	p->Output[1] = 0;
	p->OutRmn = 0;
}


/**
 * @brief      初始化低通滤波器.
 * @param[in]  memory_buffer    外部预先分配的PosLowPassFiltTypedef大小内存
 * @param[in]  freq    滤波器截止频率
 * @param[in]  sampFreq    滤波器更新频率
 * @return     指向已配置完成的 PosLowPassFiltTypedef 实例的指针
 */
PosLowPassFiltTypedef* PosLowPassFilt_Init(void* memory_buffer, int32 freq, int32 sampFreq)
{
	int32 Num1 = 0;
	int32 Den1 = 0;

	PosLowPassFiltTypedef* p = memory_buffer;
	p->Freq = freq;
	p->SampFreq = sampFreq;
	Num1 = 2 * pi_Q15 * p->Freq;
	Den1 = p->SampFreq << INLPF_Q_SHIFT;
	p->Ka = Den1 / Num1 + 1;
	if (p->Ka < 1) p->Ka = 1;
	
	PosLowPassFilt_Clr(p);
	
	return p;
}


/**
 * @brief      计算下一个时刻的滤波器输出值，固定时间间隔调用该函数 PosLowPassFilt会比LowPassFilt的计算时间更长一些 y(n) = ( x(n) - y(n-1) ) / K + y(n-1)
 * @param[in]  p    PosLowPassFilt_Init 成功返回的低通滤波器实例指针
 * @param[in]  Input    滤波器输入值x(n)
 * @return     滤波器输出值y(n)
 */
int32 PosLowPassFilt_realize(PosLowPassFiltTypedef* p, int32 Input)
{
	int64 temp = 0;
	int64 OutLatch = 0;


	if (((p->Freq << 1) >= p->SampFreq) || (p->Freq == 0))
	{
		p->OutData = Input;
	}
	else
	{
		OutLatch = p->OutDataQ;

		temp = ((int64)Input << INLPF_Q_SHIFT) - (int64)OutLatch + (int64)p->TempRmn;

		p->OutDataQ = temp / p->Ka;

		p->TempRmn = temp - Mul_64_32(p->OutDataQ, p->Ka);// 直接用int64* int32会引入__moddi3 (868 byte)

		p->OutDataQ += OutLatch;

		temp = p->OutDataQ + p->OutRmnLPF;

		if (temp < 0)
		{
			p->OutData = (int32)(-((-(int64)temp) >> INLPF_Q_SHIFT));
		}
		else
		{
			p->OutData = (int32)((int64)temp >> INLPF_Q_SHIFT);
		}

		p->OutRmnLPF = temp - ((int64)p->OutData << INLPF_Q_SHIFT);
	}

	return p->OutData;
}


/**
 * @brief      复位滤波器
 * @param[in]  p    PosLowPassFilt_Init 成功返回的低通滤波器实例指针
 */
void PosLowPassFilt_Clr(PosLowPassFiltTypedef* p)
{
	p->OutData = 0;
	p->OutDataQ = 0;
	p->OutRmnLPF = 0;
	p->TempRmn = 0;
}


/**
 * @brief      初始化滑动平均滤波器.
 * @param[in]  memory_buffer    外部预先分配的AvgFiltTypedef大小内存
 * @param[in]  filtSize    滤波器的深度为(1 << filtSize)
 * @return     指向已配置完成的 AvgFiltTypedef 实例的指针
 */
AvgFiltTypedef* AvgFilt_Init( void * memory_buffer, uint16 filtSize)
{
	AvgFiltTypedef* p = memory_buffer;
	
	if (filtSize > MAX_RANK)
	{
		p->FiltSize = MAX_RANK;
	}
	else
	{
		p->FiltSize = filtSize;
	}

	AvgFilt_Clr(p);
	
	return p;
}


/**
 * @brief      计算下一个时刻的滤波器输出值，固定时间间隔调用该函数 y(n) = [x(n)+x(n−1)+x(n−2)+...+x(n−N+1)] / N
 * @param[in]  p    AvgFilt_Init 成功返回的低通滤波器实例指针
 * @param[in]  Input    滤波器输入值x(n)
 * @return     滤波器输出值y(n)
 */
int16 AvgFilt_realize(AvgFiltTypedef* p, int16 Input)
{
	int32 temp32 = 0;
	
	if (p->FiltSize == 0)
	{
		p->OutData = Input;
	}
	else
	{
		p->Sum32 += Input;
		p->Sum32 -= p->Array[p->Pointer];
		p->Array[p->Pointer++] = Input;

		if (p->Pointer >= (1 << p->FiltSize))
		{
			p->Pointer = 0;
		}

		temp32 = p->Sum32 + p->OutRmnAVF;

		if (temp32 < 0)
		{
			p->OutData = (int16)(-((-(int32)temp32) >> p->FiltSize));
		}
		else
		{
			p->OutData = (int16)((int32)temp32 >> p->FiltSize);
		}

		p->OutRmnAVF += (p->Sum32 - ((int32)p->OutData << p->FiltSize));
	}
	
	return p->OutData;
}


/**
 * @brief      复位滤波器
 * @param[in]  p    AvgFilt_Init 成功返回的平滑滤波器实例指针
 */
void AvgFilt_Clr(AvgFiltTypedef* p)
{
	memset(p->Array, 0, sizeof(int16) * MAX_SIZE);
	p->Pointer = 0;
	p->Sum32 = 0;
	p->OutRmnAVF = 0;
	p->OutData = 0;

}

/********************************* END OF FILE *********************************/

