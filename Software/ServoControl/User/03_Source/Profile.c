/*
 * Copyright (c) 2021-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : Profile.c
 * Author        : Summer
 * Date          : 2021-11-15
 * Description   : Base function for profile planning.
 *
 * Record        :
 * V1.0, 2021-11-15, Summer: Created file
 */


/********************************************************************************
* Header Definition
********************************************************************************/
#include "Profile.h"


/********************************************************************************
* Macro & Structure Definition
*******************************************************************************/
typedef struct
{
	int32 StartingAngle;
	int32 TargetAngle;
	int32 MovementDuration;
	int32 AngleStep;
	int32 SubStep[6];
	int32 ElapseTime;
	int32 Jerk;
	int32 JerkApplied;
	int32 Acceleration;
	int32 AccApplied;
	int32 Acc;
	int32 Delta_Acc;
	int32 Vel;
	int32 Delta_Vel;
	int32 Pos;
	int64 Pos64;
	int32 JerkMask;
	int32 AccMask;
	//    int32 VelMask;
	int8 JerkScale;
	int8 AccScale;
	int8 VelScale;
	int8 MotionStatus;
	uint8 StartDeceleration_En;
	uint8 DecelerationFlag; // 开始减速停机标志
	uint8 TurnAround_En;
} ProfileTypeDef;


ProfileTypeDef mcPosProfile = {0};
ProfileTypeDef* pmt = &mcPosProfile;

/********************************************************************************
* Internal Routine Prototypes
********************************************************************************/

/**
 * @brief      Initialize T profile variable, need about 5ms.
 * @param[in]  MoveDistance    Negative MoveDistance means moving in the opposite direction
 * @param[in]  unit    count
 * @param[in]  MaxVel    Maximum Velocity, positive value
 * @param[in]  unit    count/cycle
 * @param[in]  MaxAcc    Maximum Acceleration, positive value
 * @param[in]  unit    count/cycle^2
 * @return     0 - No error
 */
void Position_Profile_Planning(int32 MoveDistance, int64 MaxVel, int64 MaxAcc)
{
	int64 deltaT, D, V, A; // 匀速段时间，运行距离
	int32 Acc_Duration, Cruise_Duration; // 加速段时间，匀速段时间
	
//    memset(&mcPosProfile,0, sizeof(ProfileTypeDef));		           // reset profile
	if (MoveDistance >= 0)
		D = MoveDistance;
	else
		D = -MoveDistance;
	D = D << MAXSCALE;
	Acc_Duration = MaxVel / MaxAcc;
	deltaT = (D / MaxVel) - Acc_Duration; // (D - MaxAcc * Acc_Duration * Acc_Duration) / MaxVel;

	if (deltaT > 0x7FFFFFFF) // 报错
	{
	}

	if (deltaT > 0) // 有匀速段
	{
		Cruise_Duration = deltaT;
	}
	else // 无匀速段
	{
		Acc_Duration = Sqrt_64(D / MaxAcc);
		Cruise_Duration = 0;
	}
	
	Acc_Duration++; // Acc_Duration应大于0
	if (Cruise_Duration > 0)
		Cruise_Duration++;

	pmt->MovementDuration = Acc_Duration * 2 + Cruise_Duration;	// 总运行时间
	pmt->AngleStep = MoveDistance;	// 总运行距离

    // acceleration phase
	pmt->SubStep[0] = Acc_Duration;   /* acceleration phase */

    // cruise Phase
	pmt->SubStep[1] = Acc_Duration + Cruise_Duration;   /* cruise phase */

	A = D / Acc_Duration / pmt->SubStep[1];
	V = A * Acc_Duration;

	pmt->AccScale = MAXSCALE - (Log2_64(A) - MAXSCALE);
	pmt->VelScale = MAXSCALE - (Log2_64(V) - MAXSCALE);

	if (pmt->AccScale < 0) // 超出范围增加报错？
		pmt->AccScale = 0;
	else if (pmt->AccScale > MAXSCALE)
		pmt->AccScale = MAXSCALE;

	if (pmt->VelScale < 0) // 超出范围增加报错？
		pmt->VelScale = 0;
	else if (pmt->VelScale > MAXSCALE)
		pmt->VelScale = MAXSCALE;

	pmt->AccScale = pmt->AccScale - pmt->VelScale;

	pmt->AccMask = (1 << pmt->AccScale) - 1;
//	pmt->VelMask = (1 << pmt->VelScale) - 1;

    // Acc to be used by the trajectory calculator to integrate (step by step) the target position.
	pmt->Acceleration = A >> (MAXSCALE - pmt->AccScale - pmt->VelScale);

	if (MoveDistance < 0)
		pmt->Acceleration = -pmt->Acceleration;

	pmt->ElapseTime = pmt->MovementDuration + 2;	// 总运行时间
	pmt->AccApplied = 0;

	pmt->StartDeceleration_En = 0;
	pmt->TurnAround_En = 0;

	pmt->MotionStatus = MS_READY;
	
}


/**
 * @brief      Initialize S profile variable, need about 5ms.
 * @param[in]  MoveDistance    Negative MoveDistance means moving in the opposite direction
 * @param[in]  unit    count
 * @param[in]  MaxVel    Maximum Velocity, positive value
 * @param[in]  unit    count/cycle
 * @param[in]  MaxAcc    Maximum Acceleration, positive value
 * @param[in]  unit    count/cycle^2
 * @param[in]  MaxJerk    Maximum Jerk, positive value
 * @param[in]  unit    count/cycle^3
 * @return     0 - No error
 */
void Position_Profile_Planning_S(int32 MoveDistance, int64 MaxVel, int64 MaxAcc, int64 MaxJerk)
{
	int64 Jm, Am, Vm;

	int32 Jerk_Duration = 0, Jerk_DurationMax = 0;	// 变加速段时间
	int32 Acc_Duration = 0;		// 匀加速段时间
	int32 Cruise_Duration = 0;	// 匀速段时间
	int32 First_Duration = 0;	// 匀速段前的总加速时间

	int64 Jerk_Dist;	// 加加速段总位移	S1 + S3 + S5 + S7
	int64 Full_Dist;	// 全运动段总位移	S1 + ... + S7

	
	//    memset(&mcPosProfile, 0, sizeof(ProfileTypeDef));		           // reset profile
	if (MoveDistance >= 0)
		Full_Dist = MoveDistance;
	else
		Full_Dist = -MoveDistance;
	Full_Dist = Full_Dist << MAXSCALE;

	Jerk_DurationMax = MaxAcc / MaxJerk;
	Jerk_Duration = Jerk_DurationMax; // Am=Tm*t --> t1=t3=t5=t7 = Am/Jm
	Acc_Duration = (int32)(MaxVel / MaxAcc) - Jerk_Duration; // t2=t6 = Vm/Am-t1

	if (Acc_Duration < 0)  // 没有匀加速段 // 五段S1 + S3 + S4 + S5 + S7
	{
		Jerk_Duration = Sqrt_64(MaxVel / MaxJerk);
		Acc_Duration = 0;
	}
		
	First_Duration = Jerk_Duration * 2 + Acc_Duration;
	Cruise_Duration = Full_Dist / MaxVel - First_Duration;

	if (Cruise_Duration <= 0)  // 没有匀速段
	{
		// 下面这句有可能会溢出，换种写法
//		Jerk_Dist = MaxAcc * Jerk_DurationMax * Jerk_DurationMax * 2; //  MaxAcc * MaxAcc * MaxAcc * 2 / MaxJerk / MaxJerk
//		if (Full_Dist >= Jerk_Dist)  // 有匀加速段 // 六段S1 + S2 + S3 + S5 + S6 + S7
		Jerk_Dist = (int64)Jerk_DurationMax * Jerk_DurationMax; //  MaxAcc * MaxAcc * MaxAcc * 2 / MaxJerk / MaxJerk
		if (((Full_Dist / MaxAcc) >> 1) >= Jerk_Dist)  // 有匀加速段 // 六段S1 + S2 + S3 + S5 + S6 + S7
		{
			Jerk_Duration = Jerk_DurationMax;
			First_Duration = Sqrt_64(((int64)Jerk_Duration * Jerk_Duration / 4) + Full_Dist / MaxAcc); // temp = Jerk_Duration / 2 + sqrt((Jerk_Duration / 2)^2 + Full_Dist / MaxAcc)
			Acc_Duration = First_Duration - 3 * Jerk_Duration / 2; // Acc_Duration = temp - 2 * Jerk_Duration
			Cruise_Duration = 0;
		}
		else  // 没有匀加速段 // 四段S1 + S3 + S5 + S7
		{
			Jerk_Duration = CubeRoot_U64(Full_Dist / MaxJerk / 2); //(Full_Dist/MaxJerk/2) ^ (1/3);
			Acc_Duration = 0;
			Cruise_Duration = 0;
		}		
	}
	
	// 避免截断导致的最大速度/最大加速度偏大
	Jerk_Duration++;
	if (Acc_Duration > 0)
		Acc_Duration++;
	if (Cruise_Duration > 0)
		Cruise_Duration++;

	pmt->MovementDuration = Jerk_Duration * 4 + Acc_Duration * 2 + Cruise_Duration;	// 总运行时间
	pmt->AngleStep = MoveDistance;	// 总运行距离


	// 加加速段
	pmt->SubStep[0] = Jerk_Duration;

	// 匀加速段
	pmt->SubStep[1] = Jerk_Duration + Acc_Duration;

	// 减加速段
	pmt->SubStep[2] = Jerk_Duration * 2 + Acc_Duration;

	// 匀速段
	pmt->SubStep[3] = Jerk_Duration * 2 + Acc_Duration + Cruise_Duration;

	// 加减速段
	pmt->SubStep[4] = Jerk_Duration * 3 + Acc_Duration + Cruise_Duration;

	// 匀减速段
	pmt->SubStep[5] = Jerk_Duration * 3 + Acc_Duration * 2 + Cruise_Duration;


	Jm = Full_Dist / pmt->SubStep[3] / pmt->SubStep[1] / Jerk_Duration;
	Am = Jm * Jerk_Duration;
	Vm = Am * pmt->SubStep[1];

	pmt->JerkScale = MAXSCALE - (Log2_64(Jm) - MAXSCALE);
	pmt->AccScale = MAXSCALE - (Log2_64(Am) - MAXSCALE);
	pmt->VelScale = MAXSCALE - (Log2_64(Vm) - MAXSCALE);

	if (pmt->JerkScale < 0) // 超出范围增加报错？
		pmt->JerkScale = 0;
	else if (pmt->JerkScale > MAXSCALE)
		pmt->JerkScale = MAXSCALE;

	if (pmt->AccScale < 0) // 超出范围增加报错？
		pmt->AccScale = 0;
	else if (pmt->AccScale > MAXSCALE)
		pmt->AccScale = MAXSCALE;

	if (pmt->VelScale < 0) // 超出范围增加报错？
		pmt->VelScale = 0;
	else if (pmt->VelScale > MAXSCALE)
		pmt->VelScale = MAXSCALE;


	pmt->JerkScale = pmt->JerkScale - pmt->AccScale;
	pmt->AccScale = pmt->AccScale - pmt->VelScale;

	pmt->JerkMask = (1 << pmt->JerkScale) - 1;
	pmt->AccMask = (1 << pmt->AccScale) - 1;
//	pmt->VelMask = (1 << pmt->VelScale) - 1;


	// Acc to be used by the trajectory calculator to integrate (step by step) the target position.
	pmt->Jerk = Jm >> (MAXSCALE - pmt->JerkScale - pmt->AccScale - pmt->VelScale);

	if (MoveDistance < 0)
		pmt->Jerk = -pmt->Jerk;

	pmt->ElapseTime = pmt->MovementDuration + 2;	// 总运行时间
	pmt->JerkApplied = 0;

	pmt->StartDeceleration_En = 0;
	pmt->TurnAround_En = 0;

	pmt->MotionStatus = MS_READY;
}



/**
 * @brief      T Profile planning result, call this function every cycle time.
 * @return     Target Angle
 */
int32 Position_Profile_Move(void)
{
	if (pmt->MotionStatus == MS_MOVING)
	{
		if (pmt->ElapseTime < pmt->SubStep[0])              // acceleration phase
			pmt->AccApplied = pmt->Acceleration;
		else if (pmt->ElapseTime < pmt->SubStep[1])         //
			pmt->AccApplied = 0;
		else if (((pmt->Vel >= 0 && pmt->AngleStep < 0)
			|| (pmt->Vel <= 0 && pmt->AngleStep > 0)) && (pmt->DecelerationFlag == 1))
		{
			pmt->AccApplied = 0;
			pmt->MotionStatus = MS_FINISH;
			
			pmt->DecelerationFlag = 0;
		}
		else if (pmt->ElapseTime < pmt->MovementDuration)   // deceleration phase
			pmt->AccApplied = -pmt->Acceleration;
		else if (pmt->ElapseTime == pmt->MovementDuration)
		{
			pmt->AccApplied = 0;
			pmt->MotionStatus = MS_FINISH;
		}

		pmt->Delta_Vel += pmt->AccApplied;
		pmt->Vel += (pmt->Delta_Vel >> pmt->AccScale);
		pmt->Delta_Vel &= pmt->AccMask;

//		pmt->Delta_Pos += pmt->Vel;
//		pmt->Pos += (pmt->Delta_Pos >> pmt->VelScale);
//		pmt->Delta_Pos &= pmt->VelMask;
		
		pmt->Pos64 += pmt->Vel;
		if (pmt->Pos64 >= 0) // 四舍五入
			pmt->Pos = ((pmt->Pos64 + (1 << (pmt->VelScale - 1))) >> pmt->VelScale);
		else
			pmt->Pos = -(((-pmt->Pos64) + (1 << (pmt->VelScale - 1))) >> pmt->VelScale);

		if (pmt->StartDeceleration_En == 1)
		{
			pmt->ElapseTime = pmt->SubStep[1];
			
			pmt->DecelerationFlag = 1;
			pmt->StartDeceleration_En = 0;
		}
		else if (pmt->TurnAround_En == 1)
		{
			pmt->ElapseTime = 0;
			pmt->Delta_Vel = 0;
			pmt->Vel = 0;
			pmt->Pos64 = 0;
			pmt->Pos = 0;
			pmt->TurnAround_En = 0;
		}
		else
		{
			pmt->ElapseTime++;
		}

		if (pmt->ElapseTime < pmt->MovementDuration)
			pmt->TargetAngle = pmt->StartingAngle + pmt->Pos;
		else if (pmt->ElapseTime == pmt->MovementDuration)
		{
			pmt->TargetAngle = pmt->StartingAngle + pmt->AngleStep;
			pmt->Vel = 0;
		}
	}
	else if (pmt->MotionStatus == MS_FINISH)
	{
		pmt->StartingAngle = pmt->TargetAngle;
		pmt->AccApplied = 0;
		pmt->Delta_Vel = 0;
		pmt->Vel = 0;
		pmt->Pos64 = 0;
		pmt->Pos = 0;
	}
	else if (pmt->MotionStatus == MS_IDLE)
	{
		pmt->TargetAngle = pmt->StartingAngle;
	}
	
	return pmt->TargetAngle;
}


/**
 * @brief      S Profile planning result, call this function every cycle time.
 * @return     Target Angle
 */
int32 Position_Profile_Move_S(void)
{
	if (pmt->MotionStatus == MS_MOVING)
	{
		if (pmt->ElapseTime < pmt->SubStep[0])				// 加加速段
			pmt->JerkApplied = pmt->Jerk;

		else if (pmt->ElapseTime < pmt->SubStep[1])			// 匀加速段
			pmt->JerkApplied = 0;

		else if (pmt->ElapseTime < pmt->SubStep[2])			// 减加速段
			pmt->JerkApplied = -pmt->Jerk;

		else if (pmt->ElapseTime < pmt->SubStep[3])			// 匀速段
		{
			pmt->JerkApplied = 0;
		}
		else if (((pmt->Vel >= 0 && pmt->AngleStep < 0)		  // 用于停止的时候判断减速停机
			|| (pmt->Vel <= 0 && pmt->AngleStep > 0)) && (pmt->DecelerationFlag == 1))
		{
			pmt->JerkApplied = 0;
			pmt->Acc = 0;
			pmt->Delta_Acc = 0;
			pmt->MotionStatus = MS_FINISH;
			
			pmt->DecelerationFlag = 0;
		}
		else if (pmt->ElapseTime < pmt->SubStep[4])			// 加减速段
			pmt->JerkApplied = -pmt->Jerk;

		else if (pmt->ElapseTime < pmt->SubStep[5])			// 匀减速段
			pmt->JerkApplied = 0;

		else if (pmt->ElapseTime < pmt->MovementDuration)	// 减减速段
			pmt->JerkApplied = pmt->Jerk;

		else if (pmt->ElapseTime == pmt->MovementDuration)
		{
			pmt->JerkApplied = 0;
			pmt->Acc = 0;
			pmt->Delta_Acc = 0;
			pmt->MotionStatus = MS_FINISH;
		}

		pmt->Delta_Acc += pmt->JerkApplied;
		pmt->Acc += (pmt->Delta_Acc >> pmt->JerkScale);
		pmt->Delta_Acc &= pmt->JerkMask;

		pmt->Delta_Vel += pmt->Acc;
		pmt->Vel += (pmt->Delta_Vel >> pmt->AccScale);
		pmt->Delta_Vel &= pmt->AccMask;

//		pmt->Delta_Pos += pmt->Vel;
//		pmt->Pos += (pmt->Delta_Pos >> pmt->VelScale);
//		pmt->Delta_Pos &= pmt->VelMask;
		
		pmt->Pos64 += pmt->Vel;
		if (pmt->Pos64 >= 0) // 四舍五入
			pmt->Pos = ((pmt->Pos64 + (1 << (pmt->VelScale - 1))) >> pmt->VelScale);
		else
			pmt->Pos = -(((-pmt->Pos64) + (1 << (pmt->VelScale - 1))) >> pmt->VelScale);
		
		if (pmt->StartDeceleration_En == 1)
		{
			pmt->ElapseTime = pmt->SubStep[3];

			pmt->JerkApplied = 0;
			pmt->Acc = 0;
			pmt->Delta_Acc = 0;

			pmt->DecelerationFlag = 1;
			pmt->StartDeceleration_En = 0;
		}
		else if (pmt->TurnAround_En == 1)
		{
			pmt->ElapseTime = 0;
			pmt->Delta_Acc = 0;
			pmt->Acc = 0;
			pmt->Delta_Vel = 0;
			pmt->Vel = 0;
			pmt->Pos64 = 0;
			pmt->Pos = 0;
			pmt->TurnAround_En = 0;
		}
		else
		{
			pmt->ElapseTime++;
		}
		
		if (pmt->ElapseTime < pmt->MovementDuration)
			pmt->TargetAngle = pmt->StartingAngle + pmt->Pos;
		else if (pmt->ElapseTime == pmt->MovementDuration)
			pmt->TargetAngle = pmt->StartingAngle + pmt->AngleStep;
		
	}
	else if (pmt->MotionStatus == MS_FINISH)
	{
		pmt->StartingAngle = pmt->TargetAngle;
		pmt->JerkApplied = 0;
		pmt->Delta_Acc = 0;
		pmt->Acc = 0;
		pmt->Delta_Vel = 0;
		pmt->Vel = 0;
		pmt->Pos64 = 0;
		pmt->Pos = 0;
	}
	else if (pmt->MotionStatus == MS_IDLE)
	{
		pmt->TargetAngle = pmt->StartingAngle;
	}
	
	return pmt->TargetAngle;
}



/**
 * @brief      Reset profile variable.
 */
void Position_Profile_Reset()
{
	pmt->MotionStatus = MS_READY;
//	pmt->ElapseTime = 0;
	pmt->AccApplied = 0;
	pmt->JerkApplied = 0;
	pmt->Delta_Acc = 0;
	pmt->Acc = 0;
	pmt->Delta_Vel = 0;
	pmt->Vel = 0;
	pmt->Pos64 = 0;
	pmt->Pos = 0;
}


/**
 * @brief      Align to setting initAngle.
 */
void Position_Profile_Align(int32 initPos)
{
	pmt->StartingAngle = initPos;
	pmt->TargetAngle = pmt->StartingAngle;
}


/**
 * @brief      Start update profile.
 */
void Position_Profile_StartMove(void)
{
	pmt->ElapseTime = pmt->MovementDuration + 2;
	pmt->AccApplied = 0;
	pmt->MotionStatus = MS_MOVING;
	pmt->TurnAround_En = 1;
}


/**
 * @brief      Profile Start Deceleration
 */
void Position_Profile_StartDeceleration(void)
{
	pmt->MovementDuration = pmt->MovementDuration << 1;
	pmt->StartDeceleration_En = 1;
}


/**
 * @brief      Profile start turn around and go to the reverse direction.
 */
void Position_Profile_TurnAround(void)
{
	if (pmt->MotionStatus == MS_FINISH && pmt->TurnAround_En == 0)
	{
		pmt->ElapseTime = pmt->MovementDuration + 2;
		pmt->AngleStep = -pmt->AngleStep;
		
		pmt->Jerk = -pmt->Jerk;
		pmt->JerkApplied = 0;
		pmt->Acceleration = -pmt->Acceleration;
		pmt->AccApplied = 0;
		
		pmt->MotionStatus = MS_MOVING;
		pmt->TurnAround_En = 1;
	}
}


/**
 * @brief      Clear MotionStatus.
 */
void Position_Profile_Clr(void)
{
	pmt->MotionStatus = MS_IDLE;
}


/**
 * @brief      Get profile velocity.
 * @param[in]  qepSpeedCoe
 * @return     profile velocity
 */
int32 Position_Profile_GetVel(int16 qepSpeedCoe)
{
	return ((int64)pmt->Vel * (int32)qepSpeedCoe) >> pmt->VelScale;
}


/**
 * @brief      Get MotionStatus, 当前的状态
 * @return     MotionStatus
 */
int8 Position_Profile_GetMotionStatus(void)
{
	return pmt->MotionStatus;
}


/**
 * @brief      Set MotionStatus, 当前的状态
 * @param[in]  motionStatus
 */
void Position_Profile_SetMotionStatus(int8 motionStatus)
{
	pmt->MotionStatus = motionStatus;
}