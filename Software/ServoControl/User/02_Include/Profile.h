/*
 * Copyright (c) 2021-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : Profile.h
 * Author        : Summer
 * Date          : 2021-11-15
 * Description   : Base function for profile planning.
 *
 * Record        :
 * V1.0, 2021-11-15, Summer: Created file
 */


#ifndef __PROFILE_H_
#define __PROFILE_H_

#include "fu7502.h"
#include "Math.h"


#define MAXSCALE			( 29 )
#define T_PROFILE			( 0 )
#define S_PROFILE			( 1 )


typedef enum {
	MS_IDLE = 0,
	MS_READY = 1,
	MS_MOVING = 2,
	MS_FINISH = 3,
	MS_DECELERATION = 4,
	MS_SUSPEND = 5,
	MS_PLANFAILED = -1,
} MotionStatus_t;



/**
 * @brief      Initialize profile variable, need about 5ms. Position_Profile_Planning for T profile. Position_Profile_Planning_S for S profile.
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
extern void Position_Profile_Planning(int32 MoveDistance, int64 MaxVel, int64 MaxAcc);

extern void Position_Profile_Planning_S(int32 MoveDistance, int64 MaxVel, int64 MaxAcc, int64 MaxJerk);


/**
 * @brief      Profile planning result, call this function every cycle time. Position_Profile_Move for T profile. Position_Profile_Move_S for S profile.
 * @return     Target Angle
 */
extern int32 Position_Profile_Move(void);
	
extern int32 Position_Profile_Move_S(void);
	

/**
 * @brief      Reset profile variable.
 */
extern void Position_Profile_Reset();


/**
 * @brief      Align to setting initAngle.
 */
extern void Position_Profile_Align(int32 initPos);


/**
 * @brief      Start update profile.
 */
extern void Position_Profile_StartMove(void);



/**
 * @brief      Profile Start Deceleration
 */
extern void Position_Profile_StartDeceleration(void);



/**
 * @brief      Profile start turn around and go to the reverse direction.
 */
extern void Position_Profile_TurnAround(void);

	

/**
 * @brief      Clear MotionStatus.
 */
extern void Position_Profile_Clr(void);



/**
 * @brief      Get profile velocity.
 * @param[in]  qepSpeedCoe
 * @return     profile velocity
 */
extern int32 Position_Profile_GetVel(int16 qepSpeedCoe);



/**
 * @brief      Get MotionStatus, 当前的状态
 * @return     MotionStatus
 */
extern int8 Position_Profile_GetMotionStatus(void);



/**
 * @brief      Set MotionStatus, 当前的状态
 * @param[in]  motionStatus
 */
extern void Position_Profile_SetMotionStatus(int8 motionStatus);


#endif