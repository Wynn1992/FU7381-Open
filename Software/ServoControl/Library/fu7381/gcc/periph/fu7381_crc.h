/**
 * @copyright (C) COPYRIGHT 2026 Fortiortech Shenzhen
 * @file      fu7381_crc.h
 * @author    Brad Yang, R&D
 * @since     2026-06-26 16:54:35
 * @date      2026-06-26 17:23:50
 * @note      Last modify author is Brad Yang, R&D
 * @version
 * <table>
 * <tr><th>Date <th>Version <th>Author <th>Description </tr>
 * </table>
 * @brief
 */

#ifndef __FU7381_CRC_H__
#define __FU7381_CRC_H__

/******************************************************************************///Including Header Files
 #include "fu7381.h"
/******************************************************************************///Define Macro
/******************************************************************************///Define Type
typedef struct
{
    uint16 CRC_BYTSEL;                  // 波特率倍频
    uint16 CRC_VALUESEL;               // 接收发送反向
    uint16 CRC_DATAMODE;                      // 超时时间选择
} CRC_InitTypeDef;

/******************************************************************************///External Symbols
/******************************************************************************///External Function
extern void CRC_Init();
#endif
