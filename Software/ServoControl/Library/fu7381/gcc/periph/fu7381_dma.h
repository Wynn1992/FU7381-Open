/**
 * @copyright (C) COPYRIGHT 2024 Fortiortech Shenzhen
 * @file      fu7381_dma.h
 * @author    Brad Yang, R&D
 * @since     2024-03-25 18:28:40
 * @par       Last modifier
 * Francis Cai, R&D (2024-08-23 10:49:00)
 * @brief     DMA
 */

#ifndef __FU7381_DMA_H__
#define __FU7381_DMA_H__

/******************************************************************************///Including Header Files
#include "fu7381.h"
/******************************************************************************///Define Macro
//DMA通道选择
#define DMA_Channel_0                   (0)		// DMA0
#define DMA_Channel_1                   (1)		// DMA1
#define DMA_Channel_2                   (2)		// DMA2
#define DMA_Channel_3                   (3)		// DMA3

//DMA传输数据方向选择
#define DMA_TextMode_ReqMode            (0)         // DMA读取，从外部到SRAM
#define DMA_TextMode_ExitMode           (DMATEXT)    // DMA发送，从SRAM到外部

//DMA传输数据方向选择
#define DMA_Direction_Read              (0)			// DMA读取，从外部到SRAM
#define DMA_Direction_Send              (DMADIR)	// DMA发送，从SRAM到外部

//发送模式选择
#define DMA_LoopMode_Single             (0)			// 发送模式选择 - 单次发送
#define DMA_LoopMode_Continue           (DMACONEN)	// 发送模式选择 - 循环发送

//DMA中断选择
#define DMA_Interrupt_Disable           (0)			// 不使能
#define DMA_Interrupt_Enable            (DMAIE)		// 使能

//传输半中断选择
#define DMA_HalfInterrupt_Disable       (0)			// 不使能
#define DMA_HalfInterrupt_Enable        (DMAHIE)	// 使能

//传输数据大小端选择
#define DMA_DataMode_LargeEnd           (0)			// 高位字节先接收或发送
#define DMA_DataMode_SmallEnd           (ENDIAN)	// 低位字节先接收或发送(此位的设置针对 16 位数据模式，8 位数据模式时应配置为 0)

//DMA传输数据对象选择
#define DMA_Uart1_DR                    (0)								// UART1
#define DMA_TAAWA_DR                    (DMACFG0)						// TAAWA
#define DMA_SPI1_DR                     (DMACFG1)						// SPI1
#define DMA_I2C1_DR                     (DMACFG2)						// I2C
#define DMA_T2_DR                       (DMACFG3)						// T2DR
#define DMA_T2_ARR                      (DMACFG3 | DMACFG0)				// T2ARR
#define DMA_CRC_DIN                     (DMACFG3 | DMACFG2)				// CRC
#define DMA_Monitor                     (DMACFG3 | DMACFG2 | DMACFG0)	// Monitor

#define Data_Length                     (5)

/******************************************************************************///Define Type
//typedef struct
//{
//    uint16 DMA_TextMode;                // DMAֹͣģʽ
//    uint16 DMA_LoopMode;		        // DMA循环模式配置
//    uint16 DMA_Interrupt;		        // DMA中断配置
//    uint16 DMA_HalfInterrupt;	        // DMA中断半传输配置
//    uint16 DMA_DataMode;		        // DMA 数据传输顺序配置
//    uint16 DMA_Mode;			        // DMA传输模块配置
//    uint16 DMA_Direction;		        // DMA传输方向配置
//    uint32 pData;				        // DMA传输指针地址
//    uint16 Data_LEN;			        // DMA长度配置
//} DMA_InitTypeDef;
//
/******************************************************************************///External Symbols
/******************************************************************************///External Function
extern void DMA_Init(uint8 DMA_Channel, DMA_InitTypeDef* Configuration);

#endif
