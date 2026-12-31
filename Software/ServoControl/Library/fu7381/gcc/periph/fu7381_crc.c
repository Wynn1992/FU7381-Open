/**
 * @copyright (C) COPYRIGHT 2026 Fortiortech Shenzhen
 * @file      fu7381_crc.c
 * @author    Brad Yang, R&D
 * @since     2026-06-26 16:54:14
 * @date      2026-06-26 17:26:25
 * @note      Last modify author is Brad Yang, R&D
 * @version
 * <table>
 * <tr><th>Date <th>Version <th>Author <th>Description </tr>
 * </table>
 * @brief
 */

/******************************************************************************///Including Header Files
#include "fu7381_crc.h"
#include "rv_imc_core.h"
/******************************************************************************///Define Macro
/******************************************************************************///Define Global Symbols
/******************************************************************************///Function Subject
void CRC_Init(CRC_InitTypeDef* CRC_Configuration)           //CRC-16/CCITT-FALSE
{
    uint16 CRC_CR_Config;
    CRC_CR_Config = (CRC_Configuration->CRC_BYTSEL)     |
                    (CRC_Configuration->CRC_DATAMODE);
    write_csr(CRC_CR, CRC_CR_Config);
    set_csr(CRC_CR, (CRC_Configuration->CRC_VALUESEL) | CRCDINI);            // 0：Full_0 1：Full_1
}
