/*
 * Copyright (c) 2023-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : Filter.h
 * Author        : wynn.wang
 * Date          : 2023-08-11
 * Description   : 通用滤波器
 *
 * Record        :
 * V1.0, 2023-08-11, wynn.wang: Created file
 */


/* Define to prevent recursive inclusion -------------------------------------------------------- */
#ifndef __FILTER_H__
#define __FILTER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "fu7502.h"
#include "math.h"


/*************************************************************************************///External Function
// 1st low pass filter
#define INLPF_Q_SHIFT						(15)
#define pi_Q15								(102944)


// 分配的内存大小(字节)
#define LPFILT_MEM_SIZE						( 44 )  // LowPassFiltTypedef内存大小
#define POSLPFILT_MEM_SIZE					( 36 )  // PosLowPassFiltTypedef内存大小
#define AVGFILT_MEM_SIZE					( 48 ) // AvgFiltTypedef内存大小



typedef struct LowPassFiltTypedef_t LowPassFiltTypedef;
typedef struct PosLowPassFiltTypedef_t PosLowPassFiltTypedef;
typedef struct AvgFiltTypedef_t AvgFiltTypedef;


/**
 * @brief      初始化低通滤波器: y(n) = b0 * x(n) + b1 * x(n-1) - a1 * y(n-1)
 * @param[in]  memory_buffer    外部预先分配的LowPassFiltTypedef大小内存
 * @param[in]  freq    滤波器截止频率
 * @param[in]  sampFreq    滤波器更新频率
 * @return     指向已配置完成的 LowPassFiltTypedef 实例的指针
 */
extern LowPassFiltTypedef* LowPassFilt_Init(void* memory_buffer, int32 freq, int32 sampFreq);


/**
 * @brief      计算下一个时刻的滤波器输出值，固定时间间隔调用该函数 y(n) = b0 * x(n) + b1 * x(n-1) - a1 * y(n-1)
 * @param[in]  p    LowPassFilt_Init 成功返回的低通滤波器实例指针
 * @param[in]  Input    滤波器输入值x(n)
 * @return     滤波器输出值y(n)
 */
extern int32 LowPassFilt_realize(LowPassFiltTypedef* p, int32 Input);


/**
 * @brief      复位滤波器
 * @param[in]  p    LowPassFilt_Init 成功返回的低通滤波器实例指针
 */
extern void LowPassFilt_Clr(LowPassFiltTypedef* p);


/**
 * @brief      初始化低通滤波器.
 * @param[in]  memory_buffer    外部预先分配的PosLowPassFiltTypedef大小内存
 * @param[in]  freq    滤波器截止频率
 * @param[in]  sampFreq    滤波器更新频率
 * @return     指向已配置完成的 PosLowPassFiltTypedef 实例的指针
 */
extern PosLowPassFiltTypedef* PosLowPassFilt_Init(void* memory_buffer, int32 freq, int32 sampFreq);


/**
 * @brief      计算下一个时刻的滤波器输出值，固定时间间隔调用该函数 PosLowPassFilt会比LowPassFilt的计算时间更长一些 y(n) = ( x(n) - y(n-1) ) / K + y(n-1)
 * @param[in]  p    PosLowPassFilt_Init 成功返回的低通滤波器实例指针
 * @param[in]  Input    滤波器输入值x(n)
 * @return     滤波器输出值y(n)
 */
extern int32 PosLowPassFilt_realize(PosLowPassFiltTypedef* p, int32 Input);


/**
 * @brief      复位滤波器
 * @param[in]  p    PosLowPassFilt_Init 成功返回的低通滤波器实例指针
 */
extern void PosLowPassFilt_Clr(PosLowPassFiltTypedef* p);


/**
 * @brief      初始化滑动平均滤波器.
 * @param[in]  memory_buffer    外部预先分配的AvgFiltTypedef大小内存
 * @param[in]  filtSize    滤波器的深度为(1 << filtSize)
 * @return     指向已配置完成的 AvgFiltTypedef 实例的指针
 */
extern AvgFiltTypedef* AvgFilt_Init(void* memory_buffer, uint16 filtSize);


/**
 * @brief      计算下一个时刻的滤波器输出值，固定时间间隔调用该函数 y(n) = [x(n)+x(n−1)+x(n−2)+...+x(n−N+1)] / N
 * @param[in]  p    AvgFilt_Init 成功返回的低通滤波器实例指针
 * @param[in]  Input    滤波器输入值x(n)
 * @return     滤波器输出值y(n)
 */
extern int16 AvgFilt_realize(AvgFiltTypedef* p, int16 Input);


/**
 * @brief      复位滤波器
 * @param[in]  p    AvgFilt_Init 成功返回的平滑滤波器实例指针
 */
extern void AvgFilt_Clr(AvgFiltTypedef* p);

#ifdef __cplusplus
}
#endif

#endif
