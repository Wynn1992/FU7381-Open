/**
 * @copyright (C) COPYRIGHT 2024 Fortiortech Shenzhen
 * @file      fu7381_dma.c
 * @author    Brad Yang, R&D
 * @since     2024-03-25 18:28:40
 * @par       Last modifier
 * Francis Cai, R&D (2024-08-23 10:49:00)
 * @brief     DMA功能配置
 */

/******************************************************************************///Including Header Files
#include "fu7381.h"
#include "fu7381_dma.h"
/******************************************************************************///Function Subject

/**
 * @brief      DMA初始化函数
 * @param[in]  DMA_Channel    DMA通道选择: DMA_Channel_0~DMA_Channel_5
 * @param      Configuration  DMA配置结构体,包含该结构体所有变量对寄存器的赋值
 */
void DMA_Init(uint8 DMA_Channel, DMA_InitTypeDef* Configuration)
{
    uint16 DMA_CR_Config;
    DMA_CR_Config = ((uint16)Configuration->DMA_Interrupt) |
                    ((uint16)Configuration->DMA_HalfInterrupt) |
                    ((uint16)Configuration->DMA_LoopMode) |
                    ((uint16)Configuration->DMA_Mode) |
                    ((uint16)Configuration->DMA_Direction) |
                    ((uint16)Configuration->DMA_DataMode)  |
                    ((uint16)Configuration->DMA_DataMode);

    switch (DMA_Channel)
    {
        case DMA_Channel_0:
            write_csr(DMA0_CR, DMA_CR_Config);
            write_csr(DMA0_BA, Configuration->pData);
            write_csr(DMA0_LEN, Configuration->Data_LEN);
            set_csr(DMA0_CR, DMAEN);

            break;
        case DMA_Channel_1:
            write_csr(DMA1_CR, DMA_CR_Config);
            write_csr(DMA1_BA, Configuration->pData);
            write_csr(DMA1_LEN, Configuration->Data_LEN);
            set_csr(DMA1_CR, DMAEN);

            break;

        case DMA_Channel_2:
            write_csr(DMA2_CR, DMA_CR_Config);
            write_csr(DMA2_BA, Configuration->pData);
            write_csr(DMA2_LEN, Configuration->Data_LEN);
            set_csr(DMA2_CR, DMAEN);

            break;
        case DMA_Channel_3:
            write_csr(DMA3_CR, DMA_CR_Config);
            write_csr(DMA3_BA, Configuration->pData);
            write_csr(DMA3_LEN, Configuration->Data_LEN);
            set_csr(DMA3_CR, DMAEN);

            break;

        default:
            break;
    }
}

