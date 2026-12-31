/**
 * @copyright (C) COPYRIGHT 2026 Fortiortech Shenzhen
 * @file      WDT_Test.h
 * @author    Brad Yang, R&D
 * @since     2026-05-08 14:16:22
 * @date      2026-05-08 15:36:01
 * @note      Last modify author is Brad Yang, R&D
 * @version
 * <table>
 * <tr><th>Date <th>Version <th>Author <th>Description </tr>
 * </table>
 * @brief
 */

#ifndef __WDT_TEST_H__
#define __WDT_TEST_H__

/******************************************************************************///Including Header Files
#include "fu7381.h"
/******************************************************************************///Define Macro
#define IWDT_COMMEND_Unlock         (0x5555)
#define IWDT_COMMEND_Refresh        (0xAAAA)
#define IWDT_COMMEND_Start          (0xCCCC)
#define IWDT_COMMEND_STOP           (0x2222)

/******************************************************************************///Define Type
/**
 * @enum 独立看门狗初始化
 * @brief 设定独立看门狗重载值
 */
typedef struct
{
    uint32 WindowReload;     /* 窗口看门狗窗口值高八位 */
    uint32 PreReload;        /* 窗口看门狗复位值高八位 */
    uint32 InterruptSwtich;    /* 窗口看门狗复位值高八位 */
    uint32 Prescale;         /* 窗口看门狗分频系数 */
    uint32 ClkSourceSel;         /* 窗口看门狗分频系数 */
} WWDT_InitTypeDef;

/******************************************************************************///External Symbols
/******************************************************************************///External Function
extern void WWDT_Test();
extern void IWDT_Test();

#endif
