/**
 * @copyright (C) COPYRIGHT 2023 Fortiortech Shenzhen
 * @file      FU7381.h
 * @author    Any Lin, R&D
 * @since     2023-09-15 16:45:49
 * @date      2026-04-23 10:46:12
 * @note      Last modify author is Brad Yang, R&D
 * @version
 * @brief
 */

#ifndef __FU7381_H__
#define __FU7381_H__

/******************************************************************************///Including Header Files
#include "rv_imc_core.h"
#include "fu7381_mcu.h"
/******************************************************************************///Define Macro
typedef struct
{
	uint16 TIM_Prescaler;   // 分频选择
	uint16 TIM_Filter;      // 滤波选择
	uint16 TIM_OCMSel;      // 电平选择
	uint16 TIM_OPMSel;      // 单次模式选择
	uint16 TIM_ModeSel;     // 模式选择
	uint16 TIM_Interrupt;   // 中断选择

	uint16 TIM_ARR;         // PWM波形周期值
	uint16 TIM_DR;          // 比较匹配值
	uint16 TIM_CNTR;        // 计数值
} Timer3_InitTypeDef;

typedef struct
{
	uint16 CRC_BYTSEL;                  // 波特率倍频
	uint16 CRC_VALUESEL;               // 接收发送反向
	uint16 CRC_DATAMODE;                      // 超时时间选择
} CRC_InitTypeDef;

typedef struct
{
	uint16 DMA_TextMode;                // DMA停止模式
	uint16 DMA_LoopMode;		        // DMA循环模式配置
	uint16 DMA_Interrupt;		        // DMA中断配置
	uint16 DMA_HalfInterrupt;	        // DMA中断半传输配置
	uint16 DMA_DataMode;		        // DMA 数据传输顺序配置
	uint16 DMA_Mode;			        // DMA传输模块配置
	uint16 DMA_Direction;		        // DMA传输方向配置
	uint32 pData;				        // DMA传输指针地址
	uint16 Data_LEN;			        // DMA长度配置
} DMA_InitTypeDef;

typedef struct
{
	uint16 I2C_Mode;                    //主从机模式选择
	uint16 I2C_Filter;                  //滤波选择
	uint16 I2C_Interrupt;               //I2C中断使能
	uint16 I2C_DMAConfg;                //DMA 传输时自动发送选择

	uint16 I2C_GCMode;                  //广播模式
	uint16 I2C_ID_NUM;                  //广播模式
	uint32 I2C_Baud;                    //波特率
} I2C_InitTypeDef;

typedef struct
{
	// 输入参数
	int32 TargetAngle;            // 目标位置
	int32 PosCycle;               // 当前位置
	int16 LoopTargetValue;        // 速度环目标值
	int16 SpeedFinal;             // 当前速度
	uint16 KP_MIT;                // 位置环Kp
	uint16 KD_MIT;                // 速度环Kd
	int32 TffRef;                 // 前馈参考
	int32 LoopLimit;              // 输出限幅
	int32 TorqueFriction;         // 摩擦补偿力矩

} MIT_Control_Params;

typedef struct
{
	// 输入参数
	int32 TargetAngle;            // 目标角度
	int32 PosCycle;               // 当前位置圈数
	uint16 K_Sff;                 // 前馈速度系数
	uint16 K_Aff;                 // 前馈加速度系数
	uint16 KP_Pos;                // 位置环 Kp
	uint16 KD_Pos;                // 位置环 Kd
	int16 SpeedLimit;             // 输出速度限幅
	int16 SpeedInc;               // 速度梯形步进值
	int32 PosInc;                 // 位置梯形步进值
	int32 DetaTheta;

	// 内部状态 / 中间结果（原 PosCtrl 成员）

	int32 TargetTrapPosPrev;      // 上一次梯形位置
	int32 PosErrPrev;             // 上一次位置误差
	int32 Speed_ffPrev;           // 上一次前馈速度
	int16 PosLoopValue;           // 最终速度输出
} PosControl_Params;

typedef struct {
	uint32 SPI_SAMSEL;                  // SPI主机沿边采样选择
	uint32 SPI_CPOL;                    // 时钟空闲电平选择
	uint32 SPI_CPHA;                    // 时钟相位选择
	uint32 SPI_NSS;                     // NSS配置
	uint32 SPI_WireMod;                 // SPI双线制通信or单线制通信
	uint32 SPI_Interrupt;               // 中断使能位选择
	uint32 SPI_Mode;                    // 主从机选择

	uint32 SPI_CheckMode;               // 奇偶检验
	uint32 SPI_Delay_Befsel;            // NSS前延时
	uint32 SPI_Delay_Aftsel;            // NSS后延时
	uint32 SPI_NSSCtlSel;               // NSS软硬件控制
	uint32 SPI_DGLSel;                  // 滤波
	uint32 SPI_WidthSel;                // 数据帧选择

	uint32 SPI_Baud;                    // SPI波特率
} SPI_InitTypeDef;

typedef struct
{
	uint16 ModeSel;				        // 模式选择
	uint16 InputSel;                    // 串行输入使能
	uint16 CommunicationEnvironment;    // 单机通信和多机通信选择
	uint16 Baud;					    // 波特率
	uint16 TXCLR_SEL;                   // 中断选择
	uint16 Interrupt;                   // 中断选择
	uint16 RTOSel;                      // RTO超时中断使能
	uint16 BaudDouble;				    // 波特率倍频
	uint16 InversionMode;               // 接收发送反向
	uint16 RTOClk;                      // 超时时间选择
	uint16 CheckMode;                   // 手动第九位及奇偶校验
} UART_InitTypeDef;

/******************************************************************************///Define Type
/******************************************************************************///External Symbols
typedef void(*CRCFucntion)(CRC_InitTypeDef* config);
typedef void(*DMAFucntion)(uint8 DMAX,DMA_InitTypeDef* config);
typedef int16(*MITFucntion)(MIT_Control_Params* config);
typedef int16(*PosFucntion)(PosControl_Params* config);
typedef void(*SPIErrorFucntion)(SPI_InitTypeDef* config);
typedef void(*I2CFucntion)(I2C_InitTypeDef* config);
typedef void(*TIM3Fucntion)(Timer3_InitTypeDef* config);
typedef void(*UARTFucntion)(uint8 UartX,UART_InitTypeDef* config);


extern uint8* Core_Testpointer;
/******************************************************************************///External Function
extern void Delay_ms(uint16 ms);
extern void Delay_us(uint16 ms);


#endif
