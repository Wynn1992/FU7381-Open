/**
 * @copyright (C) COPYRIGHT 2024 Fortiortech Shenzhen
 * @file      fu7381_uart.h
 * @author    Brad Yang, R&D
 * @since     2024-03-25 18:28:40
 * @par       Last modifier
 * Francis Cai, R&D (2024-08-23 10:49:00)
 * @brief     串口通讯
 */

#ifndef __FU7381_UART_H__
#define __FU7381_UART_H__

/******************************************************************************///Including Header Files
 #include "fu7381.h"
/******************************************************************************///Define Macro
//模块选择
#define Uart1						    (0)			// UART1
#define Uart2						    (1)			// UART2

//模式选择
#define UART_Mode0					    (0)					// 模式0
#define UART_Mode1					    (UTMOD0)			// 模式1
#define UART_Mode2					    (UTMOD1)			// 模式2
#define UART_Mode3					    (UTMOD1 | UTMOD0)	// 模式3

//RTO接收超时中断使能
#define UART_RTO_Disable				(0)			// 不使能
#define UART_RTO_Enable				    (RTOIE)		// 使能

//波特率倍频选择
#define UART_BaudDoubleDisable		    (0) 		// 不使能
#define UART_BaudDoubleEnable		    (BAUDSEL)	// 使能

//串行输入选择
#define UART_InputSelDisable		    (0)		// 不使能
#define UART_InputSelEnable			    (UTREN)		// 使能

//中断选择
#define UART_InterruptDisable		    (0) 		// 不使能
#define UART_InterruptEnable		    (UTIE)	// 使能

//单机通信和多机通信选择
#define UART_SingleMode     		    (0)		// 单机
#define UART_MultiComputer  		    (UTSM2)	// 多机

//手动发送第九位及奇偶校验位
#define UART_OutputLow   			    (0)					// 手动模式TB9 = 0
#define UART_EvenCheck    			    (CHKMOD0)			// 偶校验
#define UART_OddCheck   			    (CHKMOD1)			// 奇检验
#define UART_OutputHigh  			    (CHKMOD1 | CHKMOD0)	// 手动模式TB9 = 1

//接收超时挡位选择
#define UART_RTOByte1				    (0)					// 1帧报文
#define UART_RTOByte2				    (RTOSEL0)			// 2帧报文
#define UART_RTOByte4				    (RTOSEL1)			// 4帧报文
#define UART_RTOByte8				    (RTOSEL1 | RTOSEL0)	// 8帧报文

//接收和发送反向使能
#define UART_Prohibit				    (0)					// 都不使能
#define UART_TxtReverse				    (TXINV)				// 发送反向使能
#define UART_RxReverse				    (RXINV)				// 接收反向使能
#define UART_AllPortReverse			    (TXINV | RXINV)		// 接收和发送反向都使能
                     
/******************************************************************************///Define Type
//typedef struct
//{
//    uint16 ModeSel;				        // 模式选择
//    uint16 InputSel;                    // 串行输入使能
//    uint16 CommunicationEnvironment;    // 单机通信和多机通信选择
//    uint16 Baud;					    // 波特率
//    uint16 TXCLR_SEL;                   // 中断选择
//    uint16 Interrupt;                   // 中断选择
//    uint16 RTOSel;                      // RTO超时中断使能
//    uint16 BaudDouble;				    // 波特率倍频
//    uint16 InversionMode;               // 接收发送反向
//    uint16 RTOClk;                      // 超时时间选择
//    uint16 CheckMode;                   // 手动第九位及奇偶校验
//} UART_InitTypeDef;
//
/******************************************************************************///External Symbols
/******************************************************************************///External Function
extern void Uart_Init(uint8 UartX,UART_InitTypeDef* Configuration);
extern void Uart_SendData(uint8 UartX, const uint8 Data);
extern void Uart_SendData_RunNoBlock(uint8 UartX, const uint8 Data);
extern uint8 Uart_ReceiveData_RunNoBlock(uint8 UartX);
extern uint8 Uart_ReceiveData(uint8 UartX);



#endif
