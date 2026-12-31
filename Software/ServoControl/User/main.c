/**************************** (C) COPYRIGHT 2018 FortiorTech Shenzhen **********
 * File Name          : main.c
 * Author             :
 * Version            : V1.0
 * Date               : 2023-10-19
 * Description        : fu7502x mcu main application
 ********************************************************************************
 * All Rights Reserved
 *******************************************************************************/

/********************************************************************************
 * Header Definition
 *******************************************************************************/
#include "fu7381.h"
#include "fu7381_flash.h"
#include "fu7381_uart.h"
#include "Uart_Test.h"
#include "CRC_Test.h"
#include "WDT_Test.h"
#include "fu7381_dma.h"
#include "memory.h"
/********************************************************************************
 * Macro & Structure Definition
 *******************************************************************************/

void Delay_ms(uint16 ms);
void Delay_us(uint16 ms);
void Delay_ms(uint16 ms)
{
	uint16 i,j;
	for(;ms>0;ms--)
	{
		for(i=51;i>0;i--)
			{
				for(j=200;j>0;j--)
				{
					asm volatile ("nop");
				}
			}
	}
}

void Delay_us(uint16 ms)
{
	uint16 i, j;
	for (; ms > 0; ms--)
	{
		for (j = 20; j > 0; j--)
		{
			asm volatile("nop");
		}
	}
}

void ErrorCHK()
{
//	ErrorFunctionEnter();
}

CRCFucntion CRCEnter = 0;
DMAFucntion DMAEnter = 0;
MITFucntion MITEnter = 0;
PosFucntion PosEnter = 0;
SPIErrorFucntion SPIEnter = 0;
I2CFucntion I2CEnter = 0;
TIM3Fucntion TIM3Enter = 0;
UARTFucntion UARTEnter = 0;

uint8* Core_Testpointer = 0x20000000;
uint8* RAM_Testpointer = 0x20000000;
uint32 RAM_CNT = 0;
volatile uint8 DivResult, Div1, Div2;
int16 record_MIT;
int16 record_Pos;
uint16 RST_Record;

int main(void)
{
	write_csr(0x000004c1UL, 0x90);  //CFG解锁
	write_csr(0x000004c1UL, 0x62);  //CFG解锁
//	set_csr(CCFG3, 0x8000000);// VCC过压保护不使能
//	set_csr(CCFG2, 0x80);// VDD5低压预警不使能
//	set_csr(CCFG3, 0x100000);// 1.5V过压检测不使能
	write_csr(0x000004c1UL, 0x21);//CFG关锁

	write_csr(0x00000655UL, 0x01);  //过流保护不使能
	
	
	/*----------	TIMER Test	---------------*/
//	write_csr(PA_OE, 0xFFFF);
//	set_csr(CK_CR, T2CKEN);
//	write_csr(TIM2_DR, 10000);
//	write_csr(TIM2_ARR, 20000);
//	write_csr(TIM2_CR0, 0x01);
//	write_csr(TIM2_CR1, 0x01);
//	set_csr(PH_SEL, T2BCT);
//	while (1)
//	{
//		xor_csr(PA, 0xFFFF);
//		Delay_ms(1);
//	}
	/*-----------------------------------------*/
	
	/*----------	RAM Test	---------------*/
//	memset(0x20000000, 0, 4096);
//	RAM_CNT = 0;
//	RAM_Testpointer = 0x20001000;
//	
//	for (RAM_CNT = 0x10; RAM_CNT < 0x1000; RAM_CNT++)
//	{
//		*(RAM_Testpointer + RAM_CNT) = RAM_CNT;
//	}
	/*-----------------------------------------*/
	
	/*----------	Sleep Test	---------------*/
	write_csr(PA_OE, 0x0000);
	write_csr(PA_PU, 0xFFFF);
	
//	Uart_Test();
	
	Uart_Setting();
	
	//	RAM_Testpointer = 0x20000000;
//	
//	/*--	Case1 Sleep		--*/
//	for (RAM_CNT = 0x100; RAM_CNT < 0x1000; RAM_CNT++)
//	{
//		*(RAM_Testpointer + RAM_CNT) = RAM_CNT;
//	}
//	set_csr(PA_OE, 0xff);
//	set_csr(PA, PA0);
//	Delay_ms(1000);
//	set_csr(RTC_CR, RTCEN);
//	write_csr(RTC_DR, 0x8000);
//    write_csr(PCON, 0x02);
//    asm volatile("WFI");
//	set_csr(PA, PA1);
//	
//	/*--	Case2 DSleep		--*/
//	for (RAM_CNT = 0x100; RAM_CNT < 0x1000; RAM_CNT++)
//	{
//		*(RAM_Testpointer + RAM_CNT) = RAM_CNT;
//	}

//	set_csr(CK_CR, UARTCKEN);
//	write_csr(UT1_CR0, UTMOD0 | UTEN);
//	write_csr(UT1_BAUD, 0);
//	
//	RST_Record = read_csr(RST_SR);
//	
//	write_csr(UT1_DR, 0x55);
//	Delay_ms(1);
//	write_csr(UT1_DR, RST_Record>>8);
//	Delay_ms(1);
//	write_csr(UT1_DR, RST_Record);
//	Delay_ms(1);
//	write_csr(PA_WKEN, 0x04);
//	set_csr(PA, PA4);
//	Delay_ms(500);
//	while (1)
//	{
//		xor_csr(PA, 0xFFFF);
//		Delay_ms(100);
//
//	}
//	if (readbit_csr(RST_SR, WKU_RST))
//	{
//		set_csr(PA, PA5);
//		while (1);
//	}
//	Delay_ms(1000);
//	clr_csr(CK_CR, DRVCKEN); // DRV1模块时钟不使能
//	clr_csr(MIE, IRQ_EN); // 总中断不使能
//	write_csr(PCON, 0x02);
//	asm volatile("WFI");
//	asm volatile("nop");
//	asm volatile("nop");
//	asm volatile("nop");
//	asm volatile("nop");
	while (1)
	{
		write_csr(UT1_DR, 0xA5);
		while (!readbit_csr(UT1_CR0, UTTI));
		clr_csr(UT1_CR0, UTTI);
		
//		set_csr(PA, PA6);
	}
//	set_csr(RST_CR, SFRST);
	/*-----------------------------------------*/
	
	/*----------	Core Test	---------------*/
//	TIM3Enter = 0x100082fe;	// TIM3
//	TIM3Enter(&TIM3_Config);
//	Delay_ms(1);
//	Uart_Config.Baud = 0x191;
//	Uart_Config.ModeSel = UART_Mode3;
//		 
//	UARTEnter = 0x10008354;	// Uart
//	UARTEnter(0x00, &Uart_Config);
//	Delay_ms(1);
//
//	I2CEnter = 0x100082ba;	// I2C
//	I2CEnter(&I2C_Config);
//	Delay_ms(1);
//
//	PosEnter = 0x10008186;	// Pos
//	record_Pos = PosEnter(&Pos_Config);
//	MITEnter = 0x10008112;	// MIT
//	record_MIT = MITEnter(&MIT_Config);
//	SPIEnter = 0x100080c2;	// SPI
//	SPIEnter(&SPI_Config);
//	Delay_ms(1);
//
//	DMAEnter = 0x1000801c;	// DMA
//	DMAEnter(0x00, &DMA_Config);
//	Delay_ms(1);
//
//	CRCEnter = 0x10008000;	// CRC
//	CRCEnter(&CRC_Config);
//	set_csr(PA_OE, 0xFF);
//	set_csr(PA, PA0);
//	Core_Testpointer = ErrorCHK;
//	Delay_ms(500);
//	ErrorCHK();
//	set_csr(PA, PA2);
	
	/*-- Div Zero --*/
//	set_csr(MIE, IRQ_EN);
////	set_csr(PIE, 0x20);
//	
//	
//	set_csr(PA_OE, 0xFC);
//	set_csr(PA, record_Pos);
//	set_csr(PB, record_MIT);
//	while (1)
//	{
//		TIM3Enter = 0x100082fe;	// TIM3
//		TIM3Enter(&TIM3_Config);
//		
//		write_csr(PA, 0x55);
//		Delay_ms(1);
//		write_csr(PA, 0xAA);
//		Delay_ms(1);
//		
//	}

	/*-----------------------------------------*/
	
	/*----------	ReSet Test	---------------*/
//	set_csr(PA_OE, 0xFF);
//	if (readbit_csr(RST_SR, EXT_RST))
//	{
//		set_csr(PA, PA1);
//		while (1)
//		{}
//	}
//	else if (readbit_csr(RST_SR, FLA_RST))
//	{
//		set_csr(PA, PA2);
//		while (1)
//		{}
//	}
//	set_csr(RST_CR, RSTCLR);
//	set_csr(PA, PA0);
//	Delay_ms(100);
	/*--	case1: FlashRst	--*/
//	Core_Testpointer = 0x00000000;
//	RAM_CNT = *Core_Testpointer;
	/*-----------------------------------------*/
	while (1)
	{
	}
}
