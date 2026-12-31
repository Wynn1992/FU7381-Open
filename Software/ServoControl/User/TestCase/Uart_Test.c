/**
 * @copyright (C) COPYRIGHT 2026 Fortiortech Shenzhen
 * @file      Uart_Test.c
 * @author    Brad Yang, R&D
 * @since     2026-04-21 19:36:53
 * @date      2026-04-23 17:53:25
 * @note      Last modify author is Brad Yang, R&D
 * @version
 * <table>
 * <tr><th>Date <th>Version <th>Author <th>Description </tr>
 * </table>
 * @brief
 */

/******************************************************************************///Including Header Files
#include "Uart_Test.h"
#include "fu7381_mcu.h"
#include "fu7381_dma.h"
#include "rv_imc_core.h"
/******************************************************************************///Define Macro
/******************************************************************************///Define Global Symbols
volatile uint8 Uart_Receive_DataCHK[256];
volatile uint8 Uart_Send_DataCHK[256];
/******************************************************************************///Function Subject

void Uart_Setting()
{
    UART_InitTypeDef UartConfig = {0};

    UartConfig.ModeSel = UART_Mode1;
    UartConfig.Baud = 0x1378;//0x000d;                         //Baud = 主频/波特率
    UartConfig.BaudDouble = UART_BaudDoubleDisable;
    UartConfig.InputSel = UART_InputSelEnable;
    UartConfig.CommunicationEnvironment = UART_SingleMode;
    UartConfig.Interrupt = UART_InterruptDisable;
    UartConfig.CheckMode = UART_OutputLow;
    UartConfig.RTOSel = UART_RTO_Enable;
    UartConfig.RTOClk = UART_RTOByte2;
    UartConfig.InversionMode = UART_AllPortReverse;

    Uart_Init(Uart1 ,&UartConfig);
}

void UT_Send_DMA_Setting(uint8 DMA_CHannel)
{
	DMA_InitTypeDef Uart_CMASendConfig = {0};

	Uart_CMASendConfig.DMA_Mode = DMA_Uart1_DR;
	Uart_CMASendConfig.DMA_Direction = DMA_Direction_Send;
	Uart_CMASendConfig.DMA_Interrupt = DMA_Interrupt_Enable;
	Uart_CMASendConfig.DMA_HalfInterrupt = DMA_HalfInterrupt_Disable;
	Uart_CMASendConfig.DMA_LoopMode = DMA_LoopMode_Single;
	Uart_CMASendConfig.DMA_DataMode = DMA_DataMode_LargeEnd;
	Uart_CMASendConfig.Data_LEN = 0xff;
	Uart_CMASendConfig.pData = Uart_Send_DataCHK;

	DMA_Init(DMA_CHannel, &Uart_CMASendConfig);

}

void UT_Receive_DMA_Setting(uint8 DMA_CHannel)
{
	DMA_InitTypeDef Uart_CMASendConfig = { 0 };

	Uart_CMASendConfig.DMA_Mode = DMA_Uart1_DR;
	Uart_CMASendConfig.DMA_Direction = DMA_Direction_Read;
	Uart_CMASendConfig.DMA_Interrupt = DMA_Interrupt_Enable;
	Uart_CMASendConfig.DMA_HalfInterrupt = DMA_HalfInterrupt_Enable;
	Uart_CMASendConfig.DMA_LoopMode = DMA_LoopMode_Single;
	Uart_CMASendConfig.DMA_DataMode = DMA_DataMode_LargeEnd;
	Uart_CMASendConfig.Data_LEN = 0xff;
	Uart_CMASendConfig.pData = Uart_Receive_DataCHK;

	DMA_Init(DMA_CHannel, &Uart_CMASendConfig);

}


volatile uint16 UT_StateCHK;
void Uart_Test()
{
	uint16 Uart_SendCnt = 0;
	UART_InitTypeDef UartConfig = { 0 };

    /*---   TestCase 1: Link Layer  ---*/
    /*
     * 测试说明：UART通信为全双工，测试时需检查发送端数据波形，以及接收数据的准确性和错误勘测
     * 接线说明：UART模块TXRX短接，自发自收确认波形
     * 测试流程：1、遍历发送数据
     *           2、遍历发送模式
     *           3、检查发送模式下第九位配置
     *           4、检查接收模式下第九位接收情况和CHKERR标志位
     *           5、检查RTO触发频率和设定关系
     */
#if (0)
	UartConfig.ModeSel = UART_Mode1;
	UartConfig.Baud = 0x000d;                       //Baud = 主频/波特率
	UartConfig.BaudDouble = UART_BaudDoubleDisable;
	UartConfig.InputSel = UART_InputSelEnable;
	UartConfig.CommunicationEnvironment = UART_SingleMode;
	UartConfig.Interrupt = UART_InterruptEnable;
	UartConfig.CheckMode = UART_OutputLow;
	UartConfig.RTOSel = UART_RTO_Enable;
	UartConfig.RTOClk = UART_RTOByte2;
	UartConfig.InversionMode = UART_AllPortReverse;

	Uart_Init(Uart1, &UartConfig);
	set_csr(PA_OE, PA2 | PA3| PA4| PA5| PA6);
    Delay_ms(1);
    /**---		Case1:8位数据收发检查			---**/
    clr_csr(UT1_CR0, UTMOD0 | UTMOD1);
    set_csr(UT1_CR0, UTMOD0);
    for(Uart_SendCnt = 0x0000; Uart_SendCnt < 0x100; Uart_SendCnt++)
    {
        clr_csr(UT1_CR0, UTRI);
        clr_csr(UT1_CR0, UTTI);
        write_csr(UT1_DR, Uart_SendCnt);
        while (!readbit_csr(UT1_CR0, UTTI))
        {
        	UT_StateCHK = read_csr(UT1_CR0);
        }
        while (!readbit_csr(UT1_CR0, UTRI));
        Uart_Receive_DataCHK[(Uart_SendCnt & 0xFF)] = read_csr(UT1_DR);
        if (readbit_csr(UT1_CR0, CHKERR))
        {
        	set_csr(PA, PA3);
        	clr_csr(UT1_CR0, CHKERR);
        	set_csr(PA, PA3);
        }
    }
    Delay_ms(1);

    /**---		Case2: 9位数据收发检查——第九位只发0			---**/
    clr_csr(UT1_CR0, UTMOD0 | UTMOD1);
    set_csr(UT1_CR0, UTMOD0 | UTMOD1);
    
    clr_csr(UT1_CR1, CHKMOD1 | CHKMOD0);
    for (Uart_SendCnt = 0x0000; Uart_SendCnt < 0x100; Uart_SendCnt++)
    {
    	clr_csr(UT1_CR0, UTRI);
    	clr_csr(UT1_CR0, UTTI);
    	write_csr(UT1_DR, Uart_SendCnt);
    	while (!readbit_csr(UT1_CR0, UTTI))
    	{
    		UT_StateCHK = read_csr(UT1_CR0);
    	}
    	while (!readbit_csr(UT1_CR0, UTRI));
    	Uart_Receive_DataCHK[(Uart_SendCnt & 0xFF)] = read_csr(UT1_DR);
    	if (readbit_csr(UT1_CR0, UTRB8))
    	{
    		set_csr(PA, PA2);
    	}
    	if (readbit_csr(UT1_CR0, CHKERR))
    	{
    		set_csr(PA, PA3);
    		clr_csr(UT1_CR0, CHKERR);
    		set_csr(PA, PA3);
    	}

    }
    Delay_ms(1);
    
    /**---		Case3: 9位数据收发检查——第九位只发1			---**/
    clr_csr(UT1_CR1, CHKMOD1 | CHKMOD0);
    set_csr(UT1_CR1, CHKMOD1 | CHKMOD0);
    for (Uart_SendCnt = 0x0000; Uart_SendCnt < 0x100; Uart_SendCnt++)
    {
    	clr_csr(UT1_CR0, UTRI);
    	clr_csr(UT1_CR0, UTTI);
    	write_csr(UT1_DR, Uart_SendCnt);
    	while (!readbit_csr(UT1_CR0, UTTI))
    	{
    		UT_StateCHK = read_csr(UT1_CR0);
    	}
    	while (!readbit_csr(UT1_CR0, UTRI));
    	Uart_Receive_DataCHK[(Uart_SendCnt & 0xFF)] = read_csr(UT1_DR);
    	if (!readbit_csr(UT1_CR0, UTRB8))
    	{
    		set_csr(PA, PA2);
    	}
    	if (readbit_csr(UT1_CR0, CHKERR))
    	{
    		set_csr(PA, PA3);
    		clr_csr(UT1_CR0, CHKERR);
    		set_csr(PA, PA3);
    	}

    }
    Delay_ms(1);

    /**---		Case4: 9位数据收发检查——第九位奇校验			---**/
    clr_csr(UT1_CR1, CHKMOD1 | CHKMOD0);
    set_csr(UT1_CR1, CHKMOD1);
    for (Uart_SendCnt = 0x0000; Uart_SendCnt < 0x100; Uart_SendCnt++)
    {
    	clr_csr(UT1_CR0, UTRI);
    	clr_csr(UT1_CR0, UTTI);
    	write_csr(UT1_DR, Uart_SendCnt);
    	while (!readbit_csr(UT1_CR0, UTTI))
    	{
    		UT_StateCHK = read_csr(UT1_CR0);
    	}
    	while (!readbit_csr(UT1_CR0, UTRI));
    	Uart_Receive_DataCHK[(Uart_SendCnt & 0xFF)] = read_csr(UT1_DR);
    	if (!readbit_csr(UT1_CR0, UTRB8))
    	{
    		set_csr(PA, PA2);
    	}
    	else
    	{
    		clr_csr(PA, PA2);
    	}
    	if (readbit_csr(UT1_CR0, CHKERR))
    	{
    		set_csr(PA, PA3);
    		clr_csr(UT1_CR0, CHKERR);
    		set_csr(PA, PA3);
    	}

    }
    Delay_ms(1);

    /**---		Case5: 9位数据收发检查——第九位偶校验			---**/
    clr_csr(UT1_CR1, CHKMOD1 | CHKMOD0);
    set_csr(UT1_CR1, CHKMOD0);
    for (Uart_SendCnt = 0x0000; Uart_SendCnt < 0x100; Uart_SendCnt++)
    {
    	clr_csr(UT1_CR0, UTRI);
    	clr_csr(UT1_CR0, UTTI);
    	write_csr(UT1_DR, Uart_SendCnt);
    	while (!readbit_csr(UT1_CR0, UTTI))
    	{
    		UT_StateCHK = read_csr(UT1_CR0);
    	}
    	while (!readbit_csr(UT1_CR0, UTRI));
    	Uart_Receive_DataCHK[(Uart_SendCnt & 0xFF)] = read_csr(UT1_DR);
    	if (!readbit_csr(UT1_CR0, UTRB8))
    	{
    		set_csr(PA, PA2);
    	}
    	else
    	{
    		clr_csr(PA, PA2);
    	}
    	if (readbit_csr(UT1_CR0, CHKERR))
    	{
    		set_csr(PA, PA3);
    		clr_csr(UT1_CR0, CHKERR);
    		set_csr(PA, PA3);
    	}

    }
    Delay_ms(1);

#endif

        /*---   TestCase 2: Link Layer  ---*/
    /*
     * 测试说明：UART通信为半双工，测试时需检查发送端数据波形，以及接收数据的准确性和错误勘测
     * 接线说明：UART模块TRX与上位机链接，接收上位机数据，检查接收情况
     * 测试流程：1、遍历接收数据，检查中断标志位和CHKERR情况
     *           2、遍历发送模式及发送模式
     *           3、检查发送模式下第九位配置
     */

#if (0)
	UartConfig.ModeSel = UART_Mode2;
	UartConfig.Baud = 0x000d;                       //Baud = 主频/波特率
	UartConfig.BaudDouble = UART_BaudDoubleDisable;
	UartConfig.InputSel = UART_InputSelEnable;
	UartConfig.CommunicationEnvironment = UART_SingleMode;
	UartConfig.Interrupt = UART_InterruptEnable;
	UartConfig.CheckMode = UART_OddCheck;
	UartConfig.RTOSel = UART_RTO_Enable;
	UartConfig.RTOClk = UART_RTOByte1;
	UartConfig.InversionMode = UART_Prohibit;

	Uart_Init(Uart1, &UartConfig);
	set_csr(PA_OE, PA2 | PA3 | PA4 | PA5 | PA7);
	Delay_ms(1);
	set_csr(MIE, IRQ_EN);

    /**---		Case1:8位数据收发检查			---**/
	#if(0)
	UT_Receive_DMA_Setting(DMA_Channel_0);
	set_csr(DMA0_CR, DMABSY);
	while (1)
	{
		
	}

	#else
		/**---		Case2: 9位数据收发检查——第九位奇校验			---**/
		clr_csr(UT1_CR1, CHKMOD1 | CHKMOD0);
		set_csr(UT1_CR1, CHKMOD1);
		for (Uart_SendCnt = 0x0000; Uart_SendCnt < 0x100; Uart_SendCnt++)
		{
			write_csr(UT1_DR, Uart_SendCnt);
			Delay_us(20);
		}
		Delay_ms(1);

		/**---		Case3: 9位数据收发检查——第九位偶校验			---**/
		clr_csr(UT1_CR1, CHKMOD1 | CHKMOD0);
		set_csr(UT1_CR1, CHKMOD0);
		for (Uart_SendCnt = 0x0000; Uart_SendCnt < 0x100; Uart_SendCnt++)
		{
			write_csr(UT1_DR, Uart_SendCnt);
			Delay_us(20);
		}
		Delay_ms(1);
		
		for (Uart_SendCnt = 0x0000; Uart_SendCnt < 0x100; Uart_SendCnt++)
		{
			Uart_Send_DataCHK[Uart_SendCnt] = Uart_SendCnt;
			Delay_us(20);

		}
		/**---					DMA 偶校验发送						---**/
		clr_csr(UT1_CR1, CHKMOD1 | CHKMOD0);
		set_csr(UT1_CR1, CHKMOD0);
		UT_Send_DMA_Setting(DMA_Channel_1);
		set_csr(MIE, IRQ_EN);
		set_csr(DMA1_CR, DMABSY);
		while (readbit_csr(DMA1_CR, DMABSY));
		Delay_ms(10);
		
		/**---					DMA 奇校验发送						---**/
		clr_csr(UT1_CR1, CHKMOD1 | CHKMOD0);
		set_csr(UT1_CR1, CHKMOD1);
		UT_Send_DMA_Setting(DMA_Channel_1);
		set_csr(MIE, IRQ_EN);
		set_csr(DMA1_CR, DMABSY);

		while (1)
		{

		}

	#endif
#endif
	
	        /*---   TestCase 3: Link Layer  ---*/
    /*
     * 测试说明：UART通信为全双工/半双工，测试时配置，以及接收数据的准确性和错误勘测
     * 接线说明：UART模块TX悬空，不外置上拉，检查TX的OE控制情况
     * 测试流程：1、发送数据检查TX电平控制
     */

#if (1)
	UartConfig.ModeSel = UART_Mode0;
	UartConfig.Baud = 0x000d;                       //Baud = 主频/波特率
	UartConfig.BaudDouble = UART_BaudDoubleDisable;
	UartConfig.InputSel = UART_InputSelEnable;
	UartConfig.CommunicationEnvironment = UART_MultiComputer;
	UartConfig.Interrupt = UART_InterruptEnable;
	UartConfig.CheckMode = UART_OutputHigh;
	UartConfig.RTOSel = UART_RTO_Disable;
	UartConfig.RTOClk = UART_RTOByte2;
	UartConfig.InversionMode = UART_Prohibit;

	Uart_Init(Uart1, &UartConfig);
	set_csr(PA_OE, PA2 | PA3 | PA4 | PA5 | PA7);
	set_csr(MIE, IRQ_EN);
	Delay_ms(1);
    /**---		Case1:Mode0发送检查			---**/
	clr_csr(UT1_CR0, UTMOD0 | UTMOD1);
	for (Uart_SendCnt = 0x0000; Uart_SendCnt < 0x100; Uart_SendCnt++)
	{
		write_csr(UT1_DR, Uart_SendCnt);
		Delay_us(20);
	}
	Delay_ms(1);

    /**---		Case2: Mode1发送检查			---**/
	clr_csr(UT1_CR0, UTMOD0 | UTMOD1);
	set_csr(UT1_CR0, UTMOD0 );

	clr_csr(UT1_CR1, CHKMOD1 | CHKMOD0);
	for (Uart_SendCnt = 0x0000; Uart_SendCnt < 0x100; Uart_SendCnt++)
	{
		write_csr(UT1_DR, Uart_SendCnt);
		Delay_us(20);
	}
	Delay_ms(1);


    /**---		Case3: Mode2发送检查			---**/
	clr_csr(UT1_CR0, UTMOD0 | UTMOD1);
	set_csr(UT1_CR0, UTMOD1);

	clr_csr(UT1_CR1, CHKMOD1 | CHKMOD0);
	for (Uart_SendCnt = 0x0000; Uart_SendCnt < 0x100; Uart_SendCnt++)
	{
		write_csr(UT1_DR, Uart_SendCnt);
		Delay_us(20);
	}
	Delay_ms(1);
	

    /**---		Case4: Mode3发送检查			---**/
	clr_csr(UT1_CR0, UTMOD0 | UTMOD1);
	set_csr(UT1_CR0, UTMOD0 | UTMOD1);

	clr_csr(UT1_CR1, CHKMOD1 | CHKMOD0);
	for (Uart_SendCnt = 0x0000; Uart_SendCnt < 0x100; Uart_SendCnt++)
	{
		write_csr(UT1_DR, Uart_SendCnt);
		Delay_us(20);
	}
	Delay_ms(1);


#endif
}
