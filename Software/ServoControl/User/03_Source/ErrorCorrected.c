/*
 * Copyright (c) 2024-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : ErrorCorrected.c
 * Author        : Zougi.Zou
 * Date          : 2024-12-18
 * Description   : Error corrected Function
 *
 * Record        :
 * V1.0, 2024-12-18, Zougi.Zou: Created file
 */

/********************************************************************************
* Header Definition
********************************************************************************/
#include "ErrorCorrected.h"


/********************************************************************************
* Macro & Structure Definition
*******************************************************************************/

typedef struct
{
	const ErrCorCfgTypedef* pCfg;
	int32 StartPos;							//开始位置
	int32 EndPos;							//结束位置
	int32 Interval;							//间隔距离
	int32 Protaty;							//位置循环周期
	int16 NumPoints;						//点数
	int8 En;							    //使能
	int8 RollEn;							//首尾相接使能
} ErrorCorrectionTypeDef;


ErrorCorrectionTypeDef ecCorrection = { 0 };



/********************************************************************************
* Internal Routine Prototypes
********************************************************************************/
void ErrorCorrection_Init(const ErrCorCfgTypedef* cfg);
void ErrorCorrected(void);


/**
 * @brief      Initial ErrorCorrection.
 * @param[in]  cfg    配置参数
 */
void ErrorCorrection_Init(const ErrCorCfgTypedef* cfg)
{
	ecCorrection.pCfg = cfg;
	ecCorrection.En = cfg->En;
	
	ecCorrection.StartPos = cfg->StartPos;
	ecCorrection.Interval = cfg->Interval;
	ecCorrection.Protaty = cfg->Protaty;
	
	ecCorrection.NumPoints = cfg->NumPoints;		//误差校正点数
	if (ecCorrection.NumPoints > MAX_POINTS)
	{
		ecCorrection.NumPoints = MAX_POINTS;
	}
	
	ecCorrection.RollEn = 0;
	if (ecCorrection.Protaty != 0)
	{
		// 去掉多余的点，只保留Protaty以内的点
		ecCorrection.StartPos = ecCorrection.StartPos % ecCorrection.Protaty;
		int32 intervalABS = ABS(ecCorrection.Interval);
		int16 maxPoints = ecCorrection.Protaty / intervalABS;
		if (ecCorrection.Protaty - maxPoints * intervalABS > 0)
			maxPoints++;
		
		if (ecCorrection.NumPoints > maxPoints)
			ecCorrection.NumPoints = maxPoints;
		
		// 收尾点距离小于intervalABS，才考虑首尾相接
		if(ecCorrection.Protaty - intervalABS * ecCorrection.NumPoints <= 0)
			ecCorrection.RollEn = 1;		
		
		if (ecCorrection.Interval < 0)
			ecCorrection.Protaty = -ecCorrection.Protaty;
	}
	
	ecCorrection.EndPos = ecCorrection.StartPos + ecCorrection.Interval * (ecCorrection.NumPoints - 1);
}


/**
 * @brief      Correct positon base on ErrorCorrection table.
 * @param[in]  position    position before ErrorCorrection
 * @return     position after ErrorCorrection
 */
int32 ErrorCorrection_realize(int32 position)
{
	int16 startErr, endErr, segment;
	int32 temp, correctedPos, startPos, interval;
	const int16* y_error = ecCorrection.pCfg->pPosErr;
	int32 positionSingle;
	
	correctedPos = position;
	
	if (ecCorrection.En)
	{
		// 把position调到StartPos~StartPos+Protaty之间
		if (ecCorrection.Protaty != 0)
		{
			positionSingle = (position - ecCorrection.StartPos) % ecCorrection.Protaty;
			
			if ((positionSingle < 0 && ecCorrection.Interval > 0) || (positionSingle > 0 && ecCorrection.Interval < 0))
			{
				positionSingle += ecCorrection.Protaty;
			}

			positionSingle += ecCorrection.StartPos;
		}
		else
		{
			positionSingle = position;
		}
		
		temp = positionSingle - ecCorrection.StartPos;
		segment = temp / ecCorrection.Interval;
		if ((temp < 0 && ecCorrection.Interval > 0) || (temp > 0 && ecCorrection.Interval < 0)) 
		{
			segment--;
		}

		// 进行线性插值计算出误差
		if (segment >= -1 && segment <= ecCorrection.NumPoints - 1)
		{
			if (segment == -1) // 开头段
			{
				endErr = *(y_error + segment + 1);
				if (ecCorrection.RollEn != 0) // 首尾相接
				{
					startErr = *(y_error + ecCorrection.NumPoints - 1);
					startPos = ecCorrection.EndPos - ecCorrection.Protaty;
					interval = ecCorrection.StartPos - startPos;
				}
				else
				{
					startErr = 0;
					startPos = ecCorrection.StartPos - ecCorrection.Interval;
					interval = ecCorrection.Interval;
				}	
			}
			else if(segment == ecCorrection.NumPoints - 1) // 结尾段
			{
				startErr = *(y_error + segment);
				if (ecCorrection.RollEn != 0) // 首尾相接
				{
					endErr = *y_error;
					startPos = ecCorrection.EndPos;
					interval = ecCorrection.StartPos + ecCorrection.Protaty - startPos;
				}
				else
				{
					endErr = 0;
					startPos = ecCorrection.EndPos;
					interval = ecCorrection.Interval;
				}	
			}
			else // 中间段
			{
				startErr = *(y_error + segment);
				endErr = *(y_error + segment + 1);
				startPos = ecCorrection.StartPos + ecCorrection.Interval * segment;
				interval = ecCorrection.Interval;
			}
			// 这里计算会有误差，但改成64bit/32bit耗时又长(5.2us)
//			temp = startErr + ((((position - (ecCorrection.StartPos + ecCorrection.Interval * segment)) << 8) /
//				ecCorrection.Interval * (endErr - startErr)) >> 8);
		
			temp = startErr + (int64)(positionSingle - startPos) * (endErr - startErr) / interval;
								
			correctedPos = position + temp;		//最终补偿的位置 = 被纠正的位置 + 纠正后的误差
		}
	}

	return correctedPos;
}


