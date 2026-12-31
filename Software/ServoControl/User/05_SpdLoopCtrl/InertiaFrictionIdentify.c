/*
 * Copyright (c) 2023-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : InertiaFrictionIdentify.c
 * Author        : wynn.wang
 * Date          : 2023-07-26
 * Description   : 惯量识别
 *
 * Record        :
 * V1.0, 2023-07-26, wynn.wang: Created file
 */


/********************************************************************************
 * Header Definition
 ********************************************************************************/
#include "InertiaFrictionIdentify.h"


/********************************************************************************
 * Macro & Structure Definition
 *******************************************************************************/
#define MINLENSAMP          (6)

//#define Ke                  (9.2)                    // V/m/s   V/rad/s
#define K_Te                (18.597)//(1.5*Ke)
#define SAMP_RANK           (4)
#define SAMPFLTCNT          (1 << SAMP_RANK)


typedef struct
{
	InFricIdCfgTypedef* pCfg;
	uint8 IdState;            // 0:参数为初始化 1：采样过程 2：采样完成
	uint8 RunAgainFlag;       // 该步骤未完成，需要再次运行
	uint8 SampFullFlag;       // 采样数据填满标志位
	uint16 j;                  // 加速度采样
	uint16 i;                  // 减速度采样
	uint16 SmpCnt;
	uint16 AvgCnt;

	int32 NewSpd;
	int32 OldSpd;             // 上次速度
	int32 ErrSpd;             // 速度误差
	int32 IqFlt;
	int32 OldIq;
	int32 IqAccSum;
	int32 IqDecSum;
	int32 SpdSum;
	int32 IqSum;
	int32 SpdAccSum;          // 加速阶段采样
	int32 SpdDecSum;          // 减速阶段采样
	int32 SpdAccEnd;
	uint32 Jm;				  // 辨识结果
} InFricIdTypeDef;


InFricIdTypeDef InFricId;

/********************************************************************************
 * Internal Routine Prototypes
 ********************************************************************************/
int16 SpdSamp[SAMPFLTCNT];    //用于滑动平均的速度采样值和转矩采样值
int16 TeSamp[SAMPFLTCNT];

void InFricId_Init(InFricIdCfgTypedef* cfg);
void InFricId_Reset(void);
void InFricId_SampleAcc(void);
void InFricId_SampleDec(void);
void InFricId_Flter(void);
uint32 InFricId_JmCal(void);
uint8 InFricId_realize(uint32* pJm);


/**
 * @brief      初始化惯量辨识
 * @param[in]  cfg    配置参数
 */
void InFricId_Init(InFricIdCfgTypedef* cfg)
{
    memset(&InFricId, 0, sizeof(InFricIdTypeDef));
    InFricId.pCfg = cfg;
    
    memset(SpdSamp, 0, SAMPFLTCNT * 2);
    memset(TeSamp, 0, SAMPFLTCNT * 2);
}

/**
 * @brief      复位惯量辨识
 */
void InFricId_Reset(void)
{
	InFricIdCfgTypedef* cfg = InFricId.pCfg;
	memset(&InFricId, 0, sizeof(InFricIdTypeDef));
	InFricId.pCfg = cfg;
	
	memset(SpdSamp, 0, SAMPFLTCNT * 2);
	memset(TeSamp, 0, SAMPFLTCNT * 2);
}

/**
 * @brief      加速段数据采集和处理
 */
void InFricId_SampleAcc(void)
{
    int32 SpdAcc = 0; 
    int32 IqAcc = 0;


    // 速度大于20mm/s计数，电流大于0.1A开始判断
    if ((ABS(InFricId.NewSpd) > InFricId.pCfg->SpeedStart) && (ABS(InFricId.IqFlt) > InFricId.pCfg->Cur0_1))             
    {  	
    	InFricId.ErrSpd = ABS(InFricId.NewSpd) - ABS(InFricId.OldSpd);
    	   	
    	// 速度增量大于5mm/s
        if (InFricId.ErrSpd > InFricId.pCfg->SpeedMin)
        {                       
        	SpdAcc = (InFricId.NewSpd - InFricId.OldSpd) / InFricId.SmpCnt;       	
        	InFricId.OldSpd = InFricId.NewSpd;
        	
        	if (InFricId.SmpCnt >= 2) InFricId.SmpCnt = 2;
        	IqAcc = (InFricId.OldIq + InFricId.IqFlt) / (InFricId.SmpCnt + 1);
        	InFricId.OldIq = InFricId.IqFlt;
 

        	InFricId.SpdAccSum += SpdAcc;
            InFricId.IqAccSum += IqAcc;

            InFricId.j++;
            InFricId.SmpCnt = 0;
            
            InFricId.SpdAccEnd = InFricId.NewSpd;
            
            if ((InFricId.j >= InFricId.pCfg->MaxLenSamp) || 
            	(ABS(InFricId.NewSpd) >= (InFricId.pCfg->SpeedHigh - InFricId.pCfg->SpeedDelta)))
            {
            	InFricId.IqDecSum = 0;
            	InFricId.SpdDecSum = 0;
            	
            	// 不再进行正向采样，采集负方向速度
            	InFricId.IdState = 2;                                                      	
            } 
                
        }
        else
        {
        	if (InFricId.SmpCnt > 32)
        	{
        		// 正向数据足够
        		if (InFricId.j >= InFricId.pCfg->MaxLenSamp)
        		{
        			InFricId.IqDecSum = 0;
        			InFricId.SpdDecSum = 0;  

        			InFricId.IdState = 2;
        		}
        		else
        		{
        			if (InFricId.j > 0)
        			{
        				InFricId.IqDecSum = 0;
        				InFricId.SpdDecSum = 0;
        				
        				InFricId.IdState = 2;
        			}
        			else
        			{
        				InFricId.j = 0;
        				InFricId.SpdAccSum = 0;
        				InFricId.IqAccSum = 0;
        				InFricId.RunAgainFlag = 1;
        			}
        		}
        		
        		InFricId.SmpCnt = 0;
        		InFricId.OldSpd = InFricId.NewSpd;
        		InFricId.OldIq = InFricId.IqFlt;
        	}       	       	
        }              
    }
    else
    {
    	// 正向数据足够
    	if (InFricId.j >= InFricId.pCfg->MaxLenSamp)
    	{
    		InFricId.SpdDecSum = 0;
    		InFricId.IqDecSum = 0;

    		InFricId.IdState = 2;
    		
    	}
    	else
    	{
    		if (InFricId.j > 0)
    		{
    			InFricId.IqDecSum = 0;
    			InFricId.SpdDecSum = 0;
    			
    			InFricId.IdState = 2;
    		}
    		else
    		{
    			InFricId.j = 0;
    			InFricId.SpdAccSum = 0;
    			InFricId.IqAccSum = 0;
    			InFricId.RunAgainFlag = 1;
    		}

    	}
  	
        InFricId.OldSpd = InFricId.NewSpd;
        InFricId.OldIq = InFricId.IqFlt;
        InFricId.SmpCnt = 0;
        
    }
}

/**
 * @brief      减速段数据采集和处理
 */
void InFricId_SampleDec(void)
{
    int32 SpdDec = 0;
    int32 IqDec = 0;
    
    // 速度大于20mm/s且方向和加速度时候方向一致
    if ((((InFricId.SpdAccEnd > 0) && (InFricId.NewSpd > 0) && 
    	(InFricId.NewSpd <= (InFricId.SpdAccEnd - InFricId.pCfg->SpeedDelta))) || 
    	((InFricId.SpdAccEnd < 0) && (InFricId.NewSpd < 0) && 
    	(InFricId.NewSpd >= (InFricId.SpdAccEnd + InFricId.pCfg->SpeedDelta)))) \
    	&& (ABS(InFricId.NewSpd) > InFricId.pCfg->SpeedStart))
    {   
    	InFricId.ErrSpd = ABS(InFricId.NewSpd) - ABS(InFricId.OldSpd);
    	
    	if (InFricId.ErrSpd < (-InFricId.pCfg->SpeedMin))
        {
        	SpdDec = (InFricId.NewSpd - InFricId.OldSpd) / InFricId.SmpCnt;
        	InFricId.OldSpd = InFricId.NewSpd;
        	
        	if (InFricId.SmpCnt >= 2) InFricId.SmpCnt = 2;
        	IqDec = (InFricId.OldIq + InFricId.IqFlt) /(InFricId.SmpCnt + 1);
        	InFricId.OldIq = InFricId.IqFlt;
        	
        	InFricId.SpdDecSum += SpdDec;
        	InFricId.IqDecSum += IqDec;

        	InFricId.i++;
        	InFricId.SmpCnt = 0;
        	
        	if (InFricId.i >= InFricId.j)
        	{
        		InFricId.IdState = 3;
        	}

        }
        else
        {           
        	if (InFricId.SmpCnt > 32)
        	{
        		if (InFricId.i >= InFricId.j)
        		{
        			InFricId.IdState = 3;
        		}
        		else
        		{
        			InFricId.i = 0;
        			InFricId.SpdDecSum = 0;
        			InFricId.IqDecSum = 0;
        			InFricId.RunAgainFlag = 1;
        		}
        		
        		InFricId.SmpCnt = 0;
        		InFricId.OldSpd = InFricId.NewSpd;
        		InFricId.OldIq = InFricId.IqFlt;
        	}
        }
    }
    else
    {
    	if ((InFricId.i > 0) && (ABS((int16)InFricId.NewSpd) < InFricId.pCfg->SpeedStart))
    	{
    		InFricId.IdState = 3;
    	}
    	else
    	{
    		InFricId.i = 0;
    		InFricId.SpdDecSum = 0;
    		InFricId.IqDecSum = 0;  
    		InFricId.RunAgainFlag = 1;
    	}  
    	
    	InFricId.OldSpd = InFricId.NewSpd;
    	InFricId.OldIq = InFricId.IqFlt;
    	InFricId.SmpCnt = 0;
    	
    }
}


/**
 * @brief      对电流做平滑滤波处理
 */
void InFricId_Flter(void)
{
	int16 spd = 0;
	int16 cur = 0;
	
	spd = *InFricId.pCfg->pActVel;
	cur = *InFricId.pCfg->pCmdCur;
	
/*	InFricId.SpdSum -= SpdSamp[InFricId.AvgCnt];
	SpdSamp[InFricId.AvgCnt] = (int32)spd;
	InFricId.SpdSum += SpdSamp[InFricId.AvgCnt];*/
	
	InFricId.IqSum -= (int32)TeSamp[InFricId.AvgCnt];
	TeSamp[InFricId.AvgCnt] = cur;
	InFricId.IqSum += (int32)TeSamp[InFricId.AvgCnt];

	InFricId.AvgCnt++;
	InFricId.SmpCnt++;
	
	InFricId.NewSpd = (int32)spd;
	
/*	if (InFricId.SpdSum < 0)
	{
		InFricId.NewSpd = (int32)(-((-(int32) InFricId.SpdSum) >> SAMP_RANK));
	}
	else
	{
		InFricId.NewSpd = (int32)((int32) InFricId.SpdSum >> SAMP_RANK);
	}*/
	
	if (InFricId.IqSum < 0)
	{
		InFricId.IqFlt = (int32)(-((-(int32) InFricId.IqSum) >> SAMP_RANK));
	}
	else
	{
		InFricId.IqFlt = (int32)((int32) InFricId.IqSum >> SAMP_RANK);
	}
	
	if (InFricId.AvgCnt >= SAMPFLTCNT)
	{
		InFricId.AvgCnt = 0;
		
		InFricId.SampFullFlag = 1;
	}
	
}


/**
 * @brief      惯量和摩擦力计算过程
 */
uint32 InFricId_JmCal(void)
{		
	int64 TeAccReal = 0;
	int64 TeDecReal = 0;
	int64 SpdAccAvg = 0;
	int64 SpdDecAvg = 0;
	uint32 Jm = 0;
	int64 temp = 0;
	
	TeAccReal = ABS(InFricId.IqAccSum);
	TeDecReal = ABS(InFricId.IqDecSum);
	SpdAccAvg = ABS(InFricId.SpdAccSum);
	SpdDecAvg = ABS(InFricId.SpdDecSum);

	temp = ABS(TeAccReal + TeDecReal);
	temp = temp * InFricId.pCfg->Coff_J;
	temp = temp / ABS(SpdAccAvg + SpdDecAvg);
	
	Jm = (uint32)ABS(temp);	
	
    InFricId.IdState = 4;
    
    return Jm;
}

/**
 * @brief      执行惯量辨识，放在位置环中断里
 * @param[in]  pJm    惯量辨识结果
 * @return     惯量辨识的状态
 */
uint8 InFricId_realize(uint32* pJm)
{	
	uint8 MassRest = 0;
	uint8 MassHandShake = 0;
		
	MassRest = InFricId.pCfg->EstCtrl & 0x01;
	MassHandShake = InFricId.pCfg->EstCtrl & 0x02;
	
//	usSRegInBuf[LMJRSTATUS] = InFricId.IdState;
	
	if (MassRest == 0)
	{
		InFricId.IdState = 0;
		return InFricId.IdState;
	}
	
	// step0:惯量辨识初始化
    if (InFricId.IdState == 0)
    {
    	InFricId_Reset();
        InFricId.IdState = 1;
    }
    else
    {
    	// 数据滤波采样
    	InFricId_Flter();
    	
       	// step1:加速段/减速段采样
		if (InFricId.IdState == 1)
		{
			if (InFricId.SampFullFlag == 1)
			{
				InFricId_SampleAcc();
			}
		}
		else if (InFricId.IdState == 2)
		{
			InFricId_SampleDec();
		}
		// step2:惯量和摩擦力计算
		else if (InFricId.IdState == 3)
		{
			InFricId.Jm = InFricId_JmCal();
		}
		// step3:重置状态
		else if (InFricId.IdState == 4)
		{					
			if (MassHandShake != 0 && ABS(*InFricId.pCfg->pActVel) <= InFricId.pCfg->SpeedDelta)
			{
				InFricId.IdState = 0;
			}
		}   	
    }  
    
    *pJm = InFricId.Jm;
    return InFricId.IdState;
}
