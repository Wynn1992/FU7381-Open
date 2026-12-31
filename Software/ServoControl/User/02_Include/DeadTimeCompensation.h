/*
 * Copyright (c) 2023-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : DeadTimeCompensation.h
 * Author        : ThinkPad
 * Date          : 2023-6-4
 * Description   : This file contains Dead Time Compensation.
 *
 * Record        :
 * V1.0, 2023-6-4, Summer: Created file
 */

#ifndef __DEADTIMECOMPENSATION_H__
#define __DEADTIMECOMPENSATION_H__

#include "fu7502.h"
#include "Customer.h"



/**
 * @brief      初始化死区补偿
 * @param[in]  DeadCompCurr    启动死区补偿的电流阈值
 */
extern void DeadTimeCompensationInit(int16 DeadCompCurr);


/**
 * @brief      计算死区补偿的值
 * @param[in]  Theta    当前电角度值
 * @param[in]  Id    当前D轴电流
 * @param[in]  Iq    当前Q轴电流
 */
extern void DeadTimeCompensationController(int16 Theta, int16 Id, int16 Iq);

#endif


