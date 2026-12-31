/*
 * Copyright (c) 2025-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : DynTrap.c
 * Author        : Summer
 * Date          : 2025-12-19
 * Description   : Trapezoidal velocity Profile Generator
 *
 * Record        :
 * V1.0, 2025-12-19, Summer: Created file
 */

/********************************************************************************
* Header Definition
********************************************************************************/
#include "DynTrap.h"


/********************************************************************************
* Macro & Structure Definition
*******************************************************************************/
typedef struct {
	int8 jogging;  // 1-jogging; 0-no jogging
	int8 dir_sign; // move direction, only for jogging
	int32 start_vel;   // start velocity, only for jogging + stopping
	int32 position;   // target position
	int32 velocity;   // max velocity
	int32 acceleration;
	int32 deceleration;
} TSetProfile;

typedef struct {
	int32 position;
	int32 velocity;
	int32 stop_dist;
} TMotionProfile;

typedef struct {
	int32 position;
	int32 velocity;
	int32 dyn_state;
} TOutputProfile;

struct DynTrapTypeDef_t{
	int32 delta_pos;
	int32 ProfilePoints;
	int32 direction;
	int32 dec_sig;
	int32 dec_acc;
	int8 updateFlag;
	int32 targetPosLatch;
	int32 maxVelLatch;
	int32 maxAccLatch;
	TSetProfile trgtMotion;
	TSetProfile trgtMotionLatch;
	TMotionProfile crntProfile;
	TMotionProfile nextProfile;
	TOutputProfile outputProfile;
};


typedef enum {
	DYN_MotionCompleted,
	DYN_TrapAcceleration,
	DYN_TrapDeceleration,
	DYN_TrapPlatoe
} MotionState;


/********************************************************************************
* Internal Routine Prototypes
********************************************************************************/
DynTrapTypeDef* DynTrap_Init(void* memory_buffer, int32 initPos);
void DynTrap_Update(DynTrapTypeDef* pm, int32 targetPos, uint32 maxVel, uint32 maxAcc);
void DynTrap_Target_Update(DynTrapTypeDef* pm);
int32 DynTrap_Next(DynTrapTypeDef* pm);


/**
 * @brief      初始化在线规划梯形波曲线功能
 * @param[in]  memory_buffer    外部预先分配的DynTrapTypeDef大小内存
 * @param[in]  initPos    梯形波规划的绝对初始位置值
 * @return     指向已配置完成的 DynTrapTypeDef 实例的指针
 */
DynTrapTypeDef* DynTrap_Init(void* memory_buffer, int32 initPos)
{
	DynTrapTypeDef* pm = memory_buffer;
	memset(pm, 0, sizeof(DynTrapTypeDef));
	
	pm->nextProfile.position = initPos;
	pm->outputProfile.dyn_state = DYN_MotionCompleted;
	
	return pm;
}


/**
 * @brief      在线更新目标位置、最大速度、最大加速度
 * @param[in]  pm    DynTrap_Init 成功返回的有效梯形波控制实例指针
 * @param[in]  targetPos    新绝对目标位置
 * @param[in]  maxVel    最大运动速度, 单位：count/cyclle
 * @param[in]  maxAcc    加/减速阶段最大绝对值加速度, 单位：count/cycle^2
 */
void DynTrap_Update(DynTrapTypeDef * pm, int32 targetPos, uint32 maxVel, uint32 maxAcc)
{
	uint8 trapUpdate = 0;
	
	if (pm->targetPosLatch != targetPos) // 目标位置发生变化
	{
		pm->targetPosLatch = targetPos;
		pm->trgtMotionLatch.position = pm->targetPosLatch;
		trapUpdate = 1;
	}

	if (pm->maxVelLatch != maxVel)  // 最大速度发生变化
	{
		pm->maxVelLatch = maxVel;
		pm->trgtMotionLatch.velocity = maxVel;
		if (pm->trgtMotionLatch.velocity < 1)
			pm->trgtMotionLatch.velocity = 1;
		trapUpdate = 1;
	}

	if (pm->maxAccLatch != maxAcc) // 最大加速度发生变化
	{
		pm->maxAccLatch = maxAcc;
		pm->trgtMotionLatch.acceleration = maxAcc;
		if (pm->trgtMotionLatch.acceleration < 1)
			pm->trgtMotionLatch.acceleration = 1;
		pm->trgtMotionLatch.deceleration = pm->trgtMotionLatch.acceleration;
		trapUpdate = 1;
	}

	pm->updateFlag = trapUpdate;
}


/**
 * @brief      根据新的目标位置、最大速度、最大加速度计算相应系数
 * @param[in]  pm    DynTrap_Init 成功返回的有效梯形波控制实例指针
 */
void DynTrap_Target_Update(DynTrapTypeDef * pm)
{
	int dir_prev = pm->direction;
	long dist2target;
	int AccCycle;

	pm->trgtMotion = pm->trgtMotionLatch;

	//pm->delta_pos = 0;
	if (pm->trgtMotion.jogging)
	{
		if (pm->trgtMotion.velocity == 0 && pm->trgtMotion.start_vel != 0)
			pm->nextProfile.velocity = pm->trgtMotion.start_vel;
		if (dir_prev == 0 || pm->trgtMotion.dir_sign)
			pm->direction = pm->trgtMotion.dir_sign;
		else
			pm->direction = dir_prev;
	}
	else
	{
		pm->direction = pm->trgtMotion.position >= pm->nextProfile.position ? 1 : -1;

		dist2target = pm->trgtMotion.position - pm->nextProfile.position;
		if (pm->direction < 0)
		{
			dist2target = -dist2target;
		}

		AccCycle = pm->nextProfile.velocity / pm->trgtMotion.deceleration;
		pm->nextProfile.stop_dist = ((long long)(AccCycle + 1) * (pm->nextProfile.velocity
			-((pm->trgtMotion.deceleration * AccCycle) >> 1)) - pm->nextProfile.velocity) >> DYNTRAP_VEL_SCALE;

		if (dir_prev != 0 && (pm->direction != dir_prev || pm->nextProfile.stop_dist > dist2target))
		{
			pm->dec_acc = 1;
			pm->dec_sig = 1;
			pm->direction = dir_prev;
		}
		else
		{
			pm->dec_acc = 0;
			pm->dec_sig = 0;
		}
	}
}


/**
 * @brief      计算下一个规划位置，固定时间间隔调用该函数
 * @param[in]  pm    DynTrap_Init 成功返回的有效梯形波控制实例指针
 * @return     本周期计算出的绝对规划位置输出值
 */
int32 DynTrap_Next(DynTrapTypeDef * pm)
{
	long dist2target;
	long temp32, temp322;
	long long temp64;
	short dir_sign;
	int AccCycle;
	TMotionProfile* crntPars = &pm->crntProfile;
	TMotionProfile* cmdPars = &pm->nextProfile;
	
	if (pm->updateFlag == 1) // 更新目标
	{
		DynTrap_Target_Update(pm);
		pm->updateFlag = 0;
	}
		
	pm->crntProfile = pm->nextProfile;
	pm->ProfilePoints++;

	if (pm->trgtMotion.jogging)
	{
		dir_sign = pm->trgtMotion.dir_sign;
		dist2target = 0x7fffffff;
		if (pm->trgtMotion.velocity == 0 && crntPars->velocity < pm->trgtMotion.deceleration)
		{
			cmdPars->velocity = 0;
			cmdPars->position = crntPars->position;
			pm->outputProfile.dyn_state = DYN_MotionCompleted;
			return pm->outputProfile.position;
		}
	}
	else
	{
		dist2target = pm->trgtMotion.position - crntPars->position;
		if (dist2target < 0)
		{
			dir_sign = -1;
			dist2target = -dist2target;
		}
		else
		{
			dir_sign = 1;
		}
		//temp16 = pm->trgtMotion.deceleration >> DYNTRAP_VEL_SCALE;
		//if (temp16 < 1)
		//    temp16 = 1;
		// if (dist2target <= (long) temp16 || (pm->direction != dir_sign))
		if (dist2target == 0)
		{
			cmdPars->velocity = 0;
			cmdPars->position = pm->trgtMotion.position;
			pm->outputProfile.dyn_state = DYN_MotionCompleted;
			pm->outputProfile.position = cmdPars->position;
			pm->outputProfile.velocity = crntPars->velocity >> 1;
			if (dir_sign < 0)
			{
				pm->outputProfile.velocity = -pm->outputProfile.velocity;
			}
			return pm->outputProfile.position;
		}
	}
	if ((crntPars->stop_dist >= dist2target) ||
		(crntPars->velocity > pm->trgtMotion.velocity) ||
		(pm->direction != dir_sign) || pm->dec_sig == 1)
	{
		/* deceleration Phase */
		temp32 = crntPars->velocity - pm->trgtMotion.deceleration;
		if (pm->dec_acc == 1)
		{
			if (crntPars->velocity < pm->trgtMotion.deceleration)
			{
				pm->dec_acc = 0;
				pm->dec_sig = 0;
				pm->direction = -pm->direction;
				cmdPars->velocity = -crntPars->velocity + pm->trgtMotion.deceleration;
			}
			else
			{
				cmdPars->velocity = crntPars->velocity - pm->trgtMotion.deceleration;
			}
		}
		else
		{
			if (temp32 < pm->trgtMotion.deceleration)
			{
				pm->direction = dir_sign;

				if (pm->trgtMotion.velocity < pm->trgtMotion.deceleration)
				{
					cmdPars->velocity = pm->trgtMotion.velocity;
				}
				else
				{
					cmdPars->velocity = pm->trgtMotion.deceleration; // to avoid that velocity would be zero.
				}
			}
			else
			{
				cmdPars->velocity = temp32;
			}
		}

		if (crntPars->velocity > pm->trgtMotion.velocity)
			cmdPars->velocity = temp32 < pm->trgtMotion.velocity ? pm->trgtMotion.velocity : temp32;

		pm->outputProfile.dyn_state = DYN_TrapDeceleration;
	}
	else if (crntPars->velocity < pm->trgtMotion.velocity)
	{
		/* acceleration Phase */
		temp32 = crntPars->velocity + pm->trgtMotion.acceleration;
		cmdPars->velocity = temp32 > pm->trgtMotion.velocity ? pm->trgtMotion.velocity : temp32;
		pm->outputProfile.dyn_state = DYN_TrapAcceleration;
	}
	else
	{
		/* Plateau */
		cmdPars->velocity = crntPars->velocity;
		pm->outputProfile.dyn_state = DYN_TrapPlatoe;
	}

	/* Calculate stopping distance = (velocity * velocity) / deceleration */
	// cmdPars->stop_dist = ((long long)(AccCycle + 1) * (2 * cmdPars->velocity - AccCycle
	//	* pm->trgtMotion.deceleration)) >> 17;
	AccCycle = cmdPars->velocity / pm->trgtMotion.deceleration;
	cmdPars->stop_dist = ((long long)(AccCycle + 1) * (cmdPars->velocity
		-((pm->trgtMotion.deceleration * AccCycle) >> 1)) - cmdPars->velocity) >> DYNTRAP_VEL_SCALE;


	/* Correct initial speed for deceleration */
	// calculate next dist2target
	temp32 = dist2target - ((pm->delta_pos + cmdPars->velocity) >> DYNTRAP_VEL_SCALE);

	if (pm->dec_sig == 0 && cmdPars->stop_dist > temp32)// && cmdPars->cyn_state != DYN_TrapDeceleration)
	{
		pm->dec_sig = 1;
		AccCycle = crntPars->velocity / pm->trgtMotion.deceleration;

		//cmdPars->velocity = (long)((((long long)dist2target << VEL_ACC_SCALE) - pm->delta_pos) / (AccCycle + 1))
		//	+ ((pm->trgtMotion.deceleration * AccCycle) >> 1);

		temp64 = ((long long)dist2target << DYNTRAP_VEL_SCALE) - pm->delta_pos;
		temp322 = ((pm->trgtMotion.deceleration * AccCycle) >> 1);
		temp32 = crntPars->velocity - temp322;
		temp32 += (long)(temp64 - (long long)temp32 * (AccCycle + 1)) / (AccCycle + 1);
		cmdPars->velocity = temp32 + temp322;
	}


	/* Calculate commanded position via trapezoidal integration of the velocity */
	pm->delta_pos += cmdPars->velocity;
	temp32 = (pm->delta_pos >> DYNTRAP_VEL_SCALE);
	pm->outputProfile.velocity = cmdPars->velocity;
	if (dist2target <= (long)temp32) // avoid overflow
		temp32 = dist2target;
	if (pm->direction < 0)
	{
		temp32 = -temp32;
		pm->outputProfile.velocity = -pm->outputProfile.velocity;
	}
	cmdPars->position = crntPars->position + temp32;
	pm->delta_pos &= DYNTRAP_VEL_MASK;

	pm->outputProfile.position = cmdPars->position;
	
	return pm->outputProfile.position;
}
