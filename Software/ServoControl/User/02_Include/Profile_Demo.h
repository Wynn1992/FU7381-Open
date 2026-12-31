/*
 * Copyright (c) 2021-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : Profile_Demo.h
 * Author        : Summer
 * Date          : 2021-11-15
 * Description   : Base function for profile planning.
 *
 * Record        :
 * V1.0, 2021-11-15, Summer: Created file
 */

#ifndef __PROFILE_DEMO_H_
#define __PROFILE_DEMO_H_


#include <Myproject.h>


typedef struct
{
	int32 StartingAngle;
	uint16 TimeCounter;
	uint8 Flag;
	uint8 Flag_Pre;
	uint8 Dwell_En;
	uint8 ProfileAbsStep;            // 绝对运动阶段
	uint8 ProfileAbsFlag;            // 绝对运动标志
	uint8 ProfileRndFlag;            // 往返运动标志
	uint8 ProfileRepFlag;            // 重复运动标志
	uint8 ProfileCurveType;			 // 规划曲线选择 0: T-Curve  1: S-Curve
} ProfileDemoTypeDef;


extern ProfileDemoTypeDef mcProfile;


/**
 * @brief      Initialize T profile variable
 * @param[in]  MoveDistance    Negative MoveDistance means moving in the opposite direction, unit: count
 * @param[in]  MaxVel    Maximum Velocity, positive value, unit: mm/s or rpm
 * @param[in]  MaxAcc    Maximum Acceleration, positive value, unit: mm/s^2 or rps^s
 */
extern void Motor_Profile_Init(int8 CurveType, int32 MoveDistance, int16 MaxVel, int32 MaxAcc, int32 MaxJerk);


/**
 * @brief      Initialize profile variable
 */
extern void Motor_Profile_Reset(void);

/**
 * @brief      Align profile variable
 */
extern void Motor_Profile_Align(void);
	
/**
 * @brief      Profile planning result, call this function every cycle time.
 * @return     Target Angle
 */
extern int32 Motor_Profile_Move(void);

/**
 * @brief      run serial position.
 */
extern void Motor_Profile_Update(void);

/**
 * @brief      开始减速
 */
extern void Motor_Profile_StartDeceleration(void);

/**
 * @brief      开始减速
 */
extern void Motor_Profile_Clr(void);

/**
 * @brief      位置运动的停顿时间判断，放在1ms循环里
 */
extern void Motor_Profile_TimeCount(void);

#endif