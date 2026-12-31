/*
 * Copyright (c) 2025-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : CurrentBack.c
 * Author        : wynn.wang
 * Date          : 2025-01-46
 * Description   : Current Foldback.
 *
 * Record        :
 * V1.0, 2025-01-46, wynn.wang: Created file
 */



/********************************************************************************
* Header Definition
********************************************************************************/
#include "CurrentBack.h"


/********************************************************************************
* Macro & Structure Definition
*******************************************************************************/

#define CB_RANK          ( 0 )
#define LPF_PERSENT      ( 0.95f )
#define INITSTEP         ( 0 )
#define LINEWEAKSTEP     ( 1 )
#define LPFWEAKSTEP      ( 2 )
#define RECOVERYSTEP     ( 3 )

#define _2PI_Q12         (25736L)

/* ------ 静态结构体用于固定值的变量，不清除 ------ */
typedef struct
{
	uint8 FoldbackSon;                   // 1：使能 0：禁止
	int16 InitFoldbackVal;               // 初始折返电流值
	int16 LPF_FinalVal;                  // 一阶系统的终值
	int16 LPF_FinalValTemp;
	int32 Tr;                            // 恢复时间 ms

} CurrBackStaticTypedf;

/* ------ 动态结构体用于实时变化的变量，需要清除 ------ */
typedef struct
{
	uint8 FoldbackStep;
	uint8 FoldbackCnt;
	uint8 FaultFlag;
	uint8 WarnFlag;
	uint8 FirstFlag;

	int16 FoldbackVal;                   // 折返电流值
	int16 ActCur;                        // 实际电流
	int16 Delta_Cur;                     // 电流变化率
	int16 LPF_InitVal;                   // 一阶系统的初值

	int32 TimeCount;                     // 时间计数器

} CurrBackEvalTypedf;

struct CurrBackTypedf_t
{
	CurrBackStaticTypedf Static;
	CurrBackEvalTypedf Eval;
	LowPassFiltTypedef* Filter;
	uint8 FilterMem[LPFILT_MEM_SIZE];
	CurrBackCfgTypedef* pCfg;
};

CurrBackTypedf MotorCurrBack;

/********************************************************************************
* Internal Routine Prototypes
********************************************************************************/
void CurrBackProtect_Init(CurrBackTypedf* p, CurrBackCfgTypedef * cfg);
void MotorCurrBackProtect_Init(CurrBackTypedf* p, CurrBackCfgTypedef * cfg);
void CurrBackProtect_Clr(CurrBackTypedf* p);
void MotorCurrBackProtect_Clr(CurrBackTypedf* p);
void CurrBackProtect_Update(CurrBackTypedf* p);
void MotorCurrBackProtect_Update(CurrBackTypedf* p);
int16 InitFoldbackValCalc_realize(CurrBackTypedf* p);
int16 DeltaCurCalc_realize(CurrBackTypedf* p);
void CurrBackProtect_realize(CurrBackTypedf* p);
int32 RecoveryTimeCalc_realize(CurrBackTypedf* p);
uint8 CurrBackProtect_Fault(CurrBackTypedf* p);
uint8 CurrBackProtect_Warn(CurrBackTypedf* p);


/**
 * @brief      初始化电流折返
 * @param[in]  p    指向CurrBackTypedf实例的指针
 * @param[in]  cfg    配置参数
 */
void CurrBackProtect_Init(CurrBackTypedf* p, CurrBackCfgTypedef* cfg)
{
	MotorCurrBackProtect_Init(p, cfg);
}

/**
 * @brief      初始化电流折返
 * @param[in]  p    指向CurrBackTypedf实例的指针
 * @param[in]  cfg    配置参数
 */
void MotorCurrBackProtect_Init(CurrBackTypedf* p, CurrBackCfgTypedef* cfg)
{	
	memset(&p->Static, 0, sizeof(CurrBackStaticTypedf));
	memset(&p->Eval, 0, sizeof(CurrBackEvalTypedf));
	
	p->pCfg = cfg;
	p->Static.LPF_FinalVal = p->pCfg->DriveVal;
	p->Static.LPF_FinalValTemp = LPF_PERSENT * (p->pCfg->DriveVal);
	
	p->Eval.FoldbackStep = INITSTEP;
	p->Eval.FoldbackCnt = 0;
	p->Eval.FoldbackVal = p->Static.InitFoldbackVal;
	p->Eval.TimeCount = 0;
	p->Eval.ActCur = ABS(*(p->pCfg->pActualCurrent)); // MotorCurrBackProtect_Update();	
	
	
	p->Filter = LowPassFilt_Init(p->FilterMem, ((int32)10000 << 12) / (_2PI_Q12 * p->pCfg->Tc), (int32)1000 *10);
}


/**
 * @brief      复位电流折返
 * @param[in]  p    指向CurrBackTypedf实例的指针
 */
void CurrBackProtect_Clr(CurrBackTypedf* p)
{
	MotorCurrBackProtect_Clr(p);
	
	NFOC_IQMAX = p->pCfg->CurrMax;
	NFOC_IQMIN = p->pCfg->CurrMin;
}


/**
 * @brief      复位电流折返
 * @param[in]  p    指向CurrBackTypedf实例的指针
 */
void MotorCurrBackProtect_Clr(CurrBackTypedf* p)
{
	memset(&p->Eval, 0, sizeof(CurrBackEvalTypedf));
	LowPassFilt_Clr(p->Filter);
	
	p->Eval.FoldbackStep = INITSTEP;
	p->Eval.FoldbackVal = p->Static.InitFoldbackVal;
}

/**
 * @brief      更新折返电流的相关变量
 * @param[in]  p    指向CurrBackTypedf实例的指针
 */
void CurrBackProtect_Update(CurrBackTypedf* p)
{	
	MotorCurrBackProtect_Update(p);
}

/**
 * @brief      更新折返电流的相关变量
 * @param[in]  p    指向CurrBackTypedf实例的指针
 */
void MotorCurrBackProtect_Update(CurrBackTypedf* p)
{
	p->Eval.ActCur = ABS(*(p->pCfg->pActualCurrent));
}


/**
 * @brief      计算折返电流的初始值
 * @param[in]  p    指向CurrBackTypedf实例的指针
 * @return     折返电流
 */
int16 InitFoldbackValCalc_realize(CurrBackTypedf* p)
{
	int16 FoldbackVal = 0;
	int64 temp = 0;
	
	temp = ((int64)(p->pCfg->PeakVal - p->pCfg->DriveVal)) << CB_RANK;
	temp = temp * p->pCfg->Tdelay / p->pCfg->Tc;

	temp = temp + (((int64)p->pCfg->PeakVal) << CB_RANK);

	temp = temp >> CB_RANK;
	temp = ABS(temp);
	if (temp >= 32767) temp = 32767;
	
	if (temp > p->pCfg->PeakVal)
	{
		FoldbackVal = (int16)temp;
	}
	else
	{
		FoldbackVal = p->pCfg->PeakVal;
	}
	
	return FoldbackVal;
}


/**
 * @brief      计算每一次更新的电流增量值
 * @param[in]  p    指向CurrBackTypedf实例的指针
 * @return     每一次更新的电流增量值
 */
int16 DeltaCurCalc_realize(CurrBackTypedf* p)
{
	int16 DeltaVal = 0;
	int64 temp = 0;
	
	temp = (int64)(p->Eval.ActCur - p->pCfg->DriveVal);
	temp = temp / p->pCfg->Tc;
	DeltaVal = (int16)ABS(temp);
	if (DeltaVal <= 0) DeltaVal = 1;
	return DeltaVal;
}

/**
 * @brief      计算电流折返的恢复时间
 * @param[in]  p    指向CurrBackTypedf实例的指针
 * @return     电流折返的恢复时间
 */
int32 RecoveryTimeCalc_realize(CurrBackTypedf* p)
{
	int32 Tr = 0;
	int64 temp1,temp2 = 0;

//	temp1 = ((int64)p->pCfg->PeakVal * p->pCfg->PeakVal - (int64)p->pCfg->DriveVal * p->pCfg->DriveVal) * ((int64)p->pCfg->Tdelay + ((int64)p->pCfg->Tc >> 1)); //  929,572,731,500
//	temp2 = ((int64)p->pCfg->PeakVal - (int64)p->pCfg->DriveVal) * (int64)p->pCfg->DriveVal * (int64)p->pCfg->Tc; // 296,607,275,250
	
	temp1 = ((int64)p->Eval.ActCur * p->Eval.ActCur - (int64)p->pCfg->DriveVal * p->pCfg->DriveVal) * ((int64)p->pCfg->Tdelay + ((int64)p->pCfg->Tc >> 1)); //  929,572,731,500
	temp2 = ((int64)p->Eval.ActCur - (int64)p->pCfg->DriveVal) * (int64)p->pCfg->DriveVal * (int64)p->pCfg->Tc; // 296,607,275,250
	
	Tr = (int32)((temp1 + temp2) / ((int64)p->pCfg->DriveVal * p->pCfg->DriveVal)); 
	
	if (Tr <= 0) Tr = 1;
	
	return Tr;
}


/**
 * @brief      实现复位电流折返的功能，更新电流限制IQMAX/IQMIN
 * @param[in]  p    指向CurrBackTypedf实例的指针
 */
void CurrBackProtect_realize(CurrBackTypedf* p)
{
	int16 IqMax, IqMin, FoldbackVal = 0;
		
	// 1、折返电流功能开启
	// 2、伺服上使能;
	if ((1 == *(p->pCfg->pFoldbackSon)) && (*(p->pCfg->pLoopEnable)))
	{
		p->Static.FoldbackSon = 1;
	}
	else
	{
		if (p->Static.FoldbackSon != 2)
		{
			p->Static.FoldbackSon = 0;
		}		
	}
	
	if (1 == p->Static.FoldbackSon)
	{
		p->Eval.ActCur = ABS(*(p->pCfg->pActualCurrent)); // CurrBackProtect_Update();
		
		if (++p->Eval.FoldbackCnt < p->pCfg->CurBackFreq)
		{
			return;
		}
		
		p->Eval.FoldbackCnt = 0;
		
        IqMax = (int16)NFOC_IQMAX;
        IqMin = (int16)NFOC_IQMIN;
        
		switch (p->Eval.FoldbackStep)
		{
		case INITSTEP:
		// 初始阶段	
			int32 temp = 0;
			
			temp = (int32)(p->Eval.ActCur - p->pCfg->DriveVal);
			temp = ABS(temp);
			
			if (p->Eval.ActCur > p->pCfg->DriveVal)
			{				
				p->Eval.Delta_Cur = DeltaCurCalc_realize(p);
				p->Static.InitFoldbackVal = InitFoldbackValCalc_realize(p);
                
				p->Eval.FoldbackVal = p->Static.InitFoldbackVal;
				p->Eval.FoldbackStep = LINEWEAKSTEP;
			}

			break;
		case LINEWEAKSTEP:
		// 线性衰减区
			if (p->Eval.ActCur > p->pCfg->DriveVal)
			{
				p->Eval.FoldbackVal -= p->Eval.Delta_Cur;

				if (p->Eval.FoldbackVal <= p->Eval.ActCur)
				{
					p->Eval.FoldbackVal = p->Eval.ActCur;
					p->Eval.LPF_InitVal = p->Eval.ActCur;
					p->Eval.FoldbackStep = LPFWEAKSTEP;
				}
			}
			else
			{
				p->Eval.FoldbackVal += p->Eval.Delta_Cur;
				
				if (p->Eval.FoldbackVal >= p->Static.InitFoldbackVal)
				{
					p->Eval.FoldbackVal = p->Static.InitFoldbackVal;
					p->Eval.FoldbackStep = INITSTEP;
				}
			}
			
			FoldbackVal = MIN(p->Eval.FoldbackVal, p->pCfg->PeakVal);

			IqMax = MIN(FoldbackVal, IqMax);
			IqMin = MAX(0 - FoldbackVal, IqMin);
			break;
		case LPFWEAKSTEP:
		// 一阶系统衰减区
            int16 LPF_IN = 0;

			LPF_IN = ABS((int16)p->Eval.LPF_InitVal - (int16)p->Static.LPF_FinalValTemp);
            
			if (p->Eval.ActCur > p->pCfg->DriveVal)
			{
				p->Eval.FoldbackVal = (int16)((int32) p->Eval.LPF_InitVal - LowPassFilt_realize(p->Filter, LPF_IN));

				if (p->Eval.FoldbackVal <= p->Static.LPF_FinalVal)
				{
					p->Eval.FoldbackVal = p->Static.LPF_FinalVal;
					LowPassFilt_Clr(p->Filter);
					p->Eval.TimeCount = 0;
					p->Eval.FoldbackStep = RECOVERYSTEP;
					p->Static.Tr = RecoveryTimeCalc_realize(p);
				}
			}
			else
			{
				p->Eval.FoldbackVal += p->Eval.Delta_Cur;

				if (p->Eval.FoldbackVal >= p->Static.InitFoldbackVal)
				{
					p->Eval.FoldbackVal = p->Static.InitFoldbackVal;
					p->Eval.FoldbackStep = INITSTEP;
				}
			}
						
			FoldbackVal = MIN(p->Eval.FoldbackVal, p->pCfg->PeakVal);

			IqMax = MIN(FoldbackVal, IqMax);
			IqMin = MAX(0 - FoldbackVal, IqMin);
			break;
		case RECOVERYSTEP:
		// 恢复区
			if (p->Eval.TimeCount++ >= p->Static.Tr)
			{
				p->Eval.TimeCount = p->Static.Tr;
					
				if (p->Eval.FoldbackVal >= p->Static.InitFoldbackVal)
				{
//					MotorCurrBackProtect_Clr();
					p->Eval.FoldbackVal = p->Static.InitFoldbackVal;					
					p->Eval.FoldbackStep = INITSTEP;
				}
				else
				{
					p->Eval.FoldbackVal += p->Eval.Delta_Cur;
				}
				
				FoldbackVal = MIN(p->Eval.FoldbackVal, p->pCfg->PeakVal);

				IqMax = FoldbackVal;
				IqMin = 0 - FoldbackVal;
			}
			else
			{
				p->Eval.FoldbackVal += p->Eval.Delta_Cur;
				
				if (p->Eval.FoldbackVal >= p->Static.InitFoldbackVal)
				{
					p->Eval.FoldbackVal = p->Static.InitFoldbackVal;	
				}
				
				IqMax = 0;
				IqMin = 0;
			}			
			
			break;
		default:
			break;
		}
		
		NFOC_IQMAX = (int16) IqMax;
		NFOC_IQMIN = (int16) IqMin;
	}
	else if(0 == p->Static.FoldbackSon)
	{
		CurrBackProtect_Clr(p);
		p->Static.FoldbackSon = 2;
	}
}


/**
 * @brief      获取电流折返报错标志位
 * @param[in]  p    指向CurrBackTypedf实例的指针
 * @return     电流折返报错标志位
 */
uint8 CurrBackProtect_Fault(CurrBackTypedf* p)
{
	if ((p->pCfg->FaultThresHoldVal == 0) || (p->Static.FoldbackSon != 1))
	{
		p->Eval.FaultFlag = 0;
		return p->Eval.FaultFlag;
	}
	
	if ((p->Eval.FoldbackVal < p->pCfg->FaultThresHoldVal)
	&& (p->pCfg->FaultThresHoldVal > p->pCfg->DriveVal))
	{
		p->Eval.FaultFlag = 1;
	}
	else
	{
		p->Eval.FaultFlag = 0;
	}
	
	return p->Eval.FaultFlag;
}

/**
 * @brief      获取电流折返警告标志位
 * @param[in]  p    指向CurrBackTypedf实例的指针
 * @return     电流折返警告标志位
 */
uint8 CurrBackProtect_Warn(CurrBackTypedf* p)
{
	if ((p->pCfg->WarnThresHoldVal == 0) || (p->Static.FoldbackSon != 1))
	{
		p->Eval.WarnFlag = 0;
		return p->Eval.WarnFlag;
	}

	if ((p->Eval.FoldbackVal < p->pCfg->WarnThresHoldVal)
		&& (p->pCfg->WarnThresHoldVal > p->pCfg->DriveVal))
	{
		p->Eval.WarnFlag = 1;
	}
	else
	{
		p->Eval.WarnFlag = 0;
	}
	return p->Eval.WarnFlag;
}
