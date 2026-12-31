/**
 * @copyright (C) COPYRIGHT 2024 Fortiortech Shenzhen
 * @file      fu7381_uart.c
 * @author    Brad Yang, R&D
 * @since     2024-03-25 18:28:40
 * @par       Last modifier
 * Francis Cai, R&D (2024-08-23 10:49:00)
 * @brief     串口功能
 */

/******************************************************************************///Including Header Files
#include "fu7381.h"
#include "fu7381_uart.h"
/******************************************************************************///Function Subject

/**
 * @brief       Uart模块初始化
 *             注意：波特率计算是以PLL时钟为准判断的（PLLFSEL），Setting里面时钟的选择，
 *             也以PLL方式选择为准，如果选择internal方式，需先将PLL选择24M的再勾选internal
 * @param[in]   UartX:  Uart模块选择( Uart1 或者 Uart2 )
 * @param[in]   Configuration  Uart配置结构体,包含该结构体所有变量对寄存器的赋值
 */
void Uart_Init(uint8 UartX ,UART_InitTypeDef* Configuration)
{
    uint16 ConfigSetCR0;
    uint16 ConfigSetCR1;
    uint32 ConfigBaud;

    ConfigBaud = (Configuration->Baud);
    ConfigSetCR0 = ((Configuration->ModeSel) |
                    (Configuration->InputSel ) |
                    (Configuration->CommunicationEnvironment));

    ConfigSetCR1 = ((Configuration->InversionMode) |
                    (Configuration->TXCLR_SEL) |
                    (Configuration->Interrupt) |
                    (Configuration->RTOSel) |
                    (Configuration->BaudDouble) |
                    (Configuration->CheckMode) |
                    (Configuration->RTOClk));

    if (UartX == Uart1)
    {
        set_csr(CK_CR , UARTCKEN);      //clock_control enable

        write_csr(UT1_CR0 , ConfigSetCR0);
        write_csr(UT1_CR1 , ConfigSetCR1);
        write_csr(UT1_BAUD, ConfigBaud);

        set_csr(UT1_CR0, UTEN);
    }
    else
    {
        set_csr(CK_CR , UART2CKEN);     //clock_control enable

        write_csr(UT2_CR0 , ConfigSetCR0);
        write_csr(UT2_CR1 , ConfigSetCR1);
        write_csr(UT2_BAUD, ConfigBaud);

        set_csr(UT2_CR0, UTEN);
    }
}

/**
 * @brief       Uart数据发送函数无等待
 *
 * @param[in]   UartX  Uart模块选择( Uart1 或者 Uart2 )
 * @param[in]   Data   发送数据
 */
void Uart_SendData_RunNoBlock(uint8 UartX, const uint8 Data)
{
    switch (UartX) {
    case Uart1:
        clr_csr(UT1_CR0 , UTTI);
        write_csr(UT1_DR , Data);
        break;
    case Uart2:
        clr_csr(UT2_CR0 , UTTI);
        write_csr(UT2_DR , Data);
        break;
    default:
        break;
    }
}

/**
 * @brief       Uart数据发送函数(阻塞等待发送完成)
 *
 * @param[in]   UartX  Uart模块选择( Uart1 或者 Uart2 )
 * @param[in]   Data   发送数据
 */
void Uart_SendData(uint8 UartX, const uint8 Data)
{
    switch (UartX) {
    case Uart1:
        Uart_SendData_RunNoBlock(UartX, Data);
        while (!readbit_csr(UT1_CR0 , UTTI));
        clr_csr(UT1_CR0 , UTTI);
        break;
    case Uart2:
        Uart_SendData_RunNoBlock(UartX, Data);
        while (!readbit_csr(UT2_CR0 , UTTI));
        clr_csr(UT2_CR0 , UTTI);
        break;
    default:
        break;
    }
}

/**
 * @brief       Uart数据接收函数无等待
 *
 * @param[in]   UartX  Uart模块选择( Uart1 或者 Uart2 )
 *
 * @return      返回接收数据内容
 */
uint8 Uart_ReceiveData_RunNoBlock(uint8 UartX)
{
    uint8 receive;

    switch (UartX) {
    case Uart1:
        receive = read_csr(UT1_DR);
        break;
    case Uart2:
        receive = read_csr(UT2_DR);
        break;
    default:
        return 0;
    }
    return receive;
}

/**
 * @brief       Uart数据接收函数(阻塞等待接收完成)
 *
 * @param[in]   UartX  Uart模块选择( Uart1 或者 Uart2 )
 *
 * @return      Uart收到的数据内容
 */
uint8 Uart_ReceiveData(uint8 UartX)
{
    uint8 receive = 0;

    switch (UartX) {
    case Uart1:
        while (!readbit_csr(UT1_CR0, UTRI));
        receive = Uart_ReceiveData_RunNoBlock(UartX);
        clr_csr(UT1_CR0, UTRI);
        break;
    case Uart2:
        while (!readbit_csr(UT2_CR0, UTRI));
        receive = Uart_ReceiveData_RunNoBlock(UartX);
        clr_csr(UT2_CR0, UTRI);
        break;
    default:
        break;
    }
    return receive;
}
