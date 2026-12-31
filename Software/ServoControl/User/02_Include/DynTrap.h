/*
 * Copyright (c) 2025-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : DynTrap.h
 * Author        : Summer
 * Date          : 2025-12-19
 * Description   : Trapezoidal velocity Profile Generator
 *
 * Record        :
 * V1.0, 2025-12-19, Summer: Created file
 */


#ifndef DYN_TRAP_H
#define DYN_TRAP_H


#include "fu7502.h"
#include "Math.h"


// 分配的内存大小(字节)
#define DYNTRAP_MEM_SIZE						( 120 )
// 速度/加速度的放大倍数2^16
#define DYNTRAP_VEL_SCALE						( 16 )
#define DYNTRAP_VEL_MASK						((1 << DYNTRAP_VEL_SCALE) - 1)


typedef struct DynTrapTypeDef_t DynTrapTypeDef;


/**
 * @brief      初始化在线规划梯形波曲线功能
 * @param[in]  memory_buffer    外部预先分配的DynTrapTypeDef大小内存
 * @param[in]  initPos    梯形波规划的绝对初始位置值
 * @return     指向已配置完成的 DynTrapTypeDef 实例的指针
 */
DynTrapTypeDef* DynTrap_Init(void* memory_buffer, int32 initPos);


/**
 * @brief      在线更新目标位置、最大速度、最大加速度
 * @param[in]  pm    DynTrap_Init 成功返回的有效梯形波控制实例指针
 * @param[in]  TargetPos    新绝对目标位置
 * @param[in]  maxVel    最大运动速度, 单位：count/cyclle
 * @param[in]  maxAcc    加/减速阶段最大绝对值加速度, 单位：count/cycle^2
 */
void DynTrap_Update(DynTrapTypeDef * pm, int32 TargetPos, uint32 maxVel, uint32 maxAcc);


/**
 * @brief      计算下一个规划位置，固定时间间隔调用该函数
 * @param[in]  pm    DynTrap_Init 成功返回的有效梯形波控制实例指针
 * @return     本周期计算出的绝对规划位置输出值
 */
int32 DynTrap_Next(DynTrapTypeDef * pm);


#endif
