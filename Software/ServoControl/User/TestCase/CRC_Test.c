/**
 * @copyright (C) COPYRIGHT 2026 Fortiortech Shenzhen
 * @file      CRC_Test.c
 * @author    Brad Yang, R&D
 * @since     2026-04-29 11:16:54
 * @date      2026-05-08 19:14:21
 * @note      Last modify author is Brad Yang, R&D
 * @version
 * <table>
 * <tr><th>Date <th>Version <th>Author <th>Description </tr>
 * </table>
 * @brief
 */

/******************************************************************************///Including Header Files
#include "CRC_Test.h"
#include "fu7381_dma.h"
#include "fu7381_flash.h"
#include "rv_imc_core.h"
/******************************************************************************///Define Macro
/******************************************************************************///Define Global Symbols
uint8 CRC_Test_Arr[256] = {0};
uint16 CRC_Data_Cnt;
volatile uint16 CRC_RecordChk[4];
/******************************************************************************///Function Subject

void CRC_Config()			//CRC-16/CCITT-FALSE
{
    clr_csr(CRC_CR, BYT_SEL1);          // 00: 1Byte        01: 2Byte
    clr_csr(CRC_CR, BYT_SEL0);          // 10: 4Byte

    clr_csr(CRC_CR, RESINV);            // 0：正常输出   1：输出反转
    clr_csr(CRC_CR, DATINV);            // 0：输入反转   1：数据正常输入

    set_csr(CRC_CR, CRCVAL | CRCDINI);            // 0：Full_0 1：Full_1
}

void CRC_Test()
{
	clr_csr(CRC_CR, RESINV);            // 0：正常输出   1：输出反转
	clr_csr(CRC_CR, DATINV);            // 0：输入反转   1：数据正常输入

	/*-----				Case1:Init_Test			-----*/
	set_csr(CRC_CR, CRCDINI);
	CRC_RecordChk[0] = read_csr(CRC_DR);
	
	set_csr(CRC_CR, CRCVAL | CRCDINI);            // 0：Full_0 1：Full_1
	CRC_RecordChk[0] = read_csr(CRC_DR);

	/*-----				Case2:ByteSel_Test			-----*/
	clr_csr(CRC_CR, RESINV);            // 0：正常输出   1：输出反转
	clr_csr(CRC_CR, DATINV);            // 0：输入反转   1：数据正常输入
	set_csr(CRC_CR, CRCVAL | CRCDINI);            // 0：Full_0 1：Full_1

    /*- 1Byte-*/
	clr_csr(CRC_CR, BYT_SEL1);          // 00: 1Byte        01: 2Byte
	clr_csr(CRC_CR, BYT_SEL0);          // 10: 4Byte
	set_csr(CRC_CR, CRCVAL | CRCDINI);            // 0：Full_0 1：Full_1
	write_csr(CRC_DIN, 0x12345678); 
//	asm volatile("nop");
	write_csr(CRC_DIN, 0x12345678); 
//	asm volatile("nop");
	write_csr(CRC_DIN, 0x12345678); 
//	asm volatile("nop");
	write_csr(CRC_DIN, 0x12345678); 
//	asm volatile("nop");
    CRC_RecordChk[0] = read_csr(CRC_DR);
    clr_csr(PA, PA2);

    /*- 2Byte-*/
    set_csr(CRC_CR, BYT_SEL0);          // 10: 4Byte
    clr_csr(CRC_CR, BYT_SEL1);          // 00: 1Byte        01: 2Byte
    set_csr(CRC_CR, CRCVAL | CRCDINI);            // 0：Full_0 1：Full_1
    write_csr(CRC_DIN, 0x12345678); 
//    asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); 
//    asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); 
//    asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); 
//    asm volatile("nop"); asm volatile("nop");
    CRC_RecordChk[1] = read_csr(CRC_DR);
    
    /*- 4Byte-*/
    clr_csr(CRC_CR, BYT_SEL0);          // 10: 4Byte
    set_csr(CRC_CR, BYT_SEL1);          // 00: 1Byte        01: 2Byte
    set_csr(CRC_CR, CRCVAL | CRCDINI);            // 0：Full_0 1：Full_1
    write_csr(CRC_DIN, 0x12345678); 
//    asm volatile("nop"); asm volatile("nop"); asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); 
//    asm volatile("nop"); asm volatile("nop"); asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); 
//    asm volatile("nop"); asm volatile("nop"); asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); 
//    asm volatile("nop"); asm volatile("nop"); asm volatile("nop"); asm volatile("nop");
    CRC_RecordChk[2] = read_csr(CRC_DR);

    /*-----				Case3:Input/Output_Test			-----*/
    /*-- Only RESINV --*/
    set_csr(CRC_CR, RESINV);            // 0：正常输出   1：输出反转
    clr_csr(CRC_CR, DATINV);            // 0：输入反转   1：数据正常输入
    set_csr(CRC_CR, CRCVAL | CRCDINI);            // 0：Full_0 1：Full_1

    /*- 1Byte-*/
    clr_csr(CRC_CR, BYT_SEL1);          // 00: 1Byte        01: 2Byte
    clr_csr(CRC_CR, BYT_SEL0);          // 10: 4Byte
    set_csr(CRC_CR, CRCVAL | CRCDINI);            // 0：Full_0 1：Full_1
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop");
    CRC_RecordChk[0] = read_csr(CRC_DR);
    clr_csr(PA, PA2);

    /*- 2Byte-*/
    set_csr(CRC_CR, BYT_SEL0);          // 10: 4Byte
    clr_csr(CRC_CR, BYT_SEL1);          // 00: 1Byte        01: 2Byte
    set_csr(CRC_CR, CRCVAL | CRCDINI);            // 0：Full_0 1：Full_1
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop");
    CRC_RecordChk[1] = read_csr(CRC_DR);

    /*- 4Byte-*/
    clr_csr(CRC_CR, BYT_SEL0);          // 10: 4Byte
    set_csr(CRC_CR, BYT_SEL1);          // 00: 1Byte        01: 2Byte
    set_csr(CRC_CR, CRCVAL | CRCDINI);            // 0：Full_0 1：Full_1
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop"); asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop"); asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop"); asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop"); asm volatile("nop"); asm volatile("nop");
    CRC_RecordChk[2] = read_csr(CRC_DR);


    /*-- Only DATINV --*/
    clr_csr(CRC_CR, RESINV);            // 0：正常输出   1：输出反转
    set_csr(CRC_CR, DATINV);            // 0：输入反转   1：数据正常输入
    set_csr(CRC_CR, CRCVAL | CRCDINI);            // 0：Full_0 1：Full_1

    /*- 1Byte-*/
    clr_csr(CRC_CR, BYT_SEL1);          // 00: 1Byte        01: 2Byte
    clr_csr(CRC_CR, BYT_SEL0);          // 10: 4Byte
    set_csr(CRC_CR, CRCVAL | CRCDINI);            // 0：Full_0 1：Full_1
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop");
    CRC_RecordChk[0] = read_csr(CRC_DR);
    clr_csr(PA, PA2);

    /*- 2Byte-*/
    set_csr(CRC_CR, BYT_SEL0);          // 10: 4Byte
    clr_csr(CRC_CR, BYT_SEL1);          // 00: 1Byte        01: 2Byte
    set_csr(CRC_CR, CRCVAL | CRCDINI);            // 0：Full_0 1：Full_1
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop");
    CRC_RecordChk[1] = read_csr(CRC_DR);

    /*- 4Byte-*/
    clr_csr(CRC_CR, BYT_SEL0);          // 10: 4Byte
    set_csr(CRC_CR, BYT_SEL1);          // 00: 1Byte        01: 2Byte
    set_csr(CRC_CR, CRCVAL | CRCDINI);            // 0：Full_0 1：Full_1
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop"); asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop"); asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop"); asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop"); asm volatile("nop"); asm volatile("nop");
    CRC_RecordChk[2] = read_csr(CRC_DR);


    /*-- RESINV DATINV --*/
    set_csr(CRC_CR, RESINV);            // 0：正常输出   1：输出反转
    set_csr(CRC_CR, DATINV);            // 0：输入反转   1：数据正常输入
    set_csr(CRC_CR, CRCVAL | CRCDINI);            // 0：Full_0 1：Full_1

    /*- 1Byte-*/
    clr_csr(CRC_CR, BYT_SEL1);          // 00: 1Byte        01: 2Byte
    clr_csr(CRC_CR, BYT_SEL0);          // 10: 4Byte
    set_csr(CRC_CR, CRCVAL | CRCDINI);            // 0：Full_0 1：Full_1
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop");
    CRC_RecordChk[0] = read_csr(CRC_DR);
    clr_csr(PA, PA2);

    /*- 2Byte-*/
    set_csr(CRC_CR, BYT_SEL0);          // 10: 4Byte
    clr_csr(CRC_CR, BYT_SEL1);          // 00: 1Byte        01: 2Byte
    set_csr(CRC_CR, CRCVAL | CRCDINI);            // 0：Full_0 1：Full_1
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop");
    CRC_RecordChk[1] = read_csr(CRC_DR);

    /*- 4Byte-*/
    clr_csr(CRC_CR, BYT_SEL0);          // 10: 4Byte
    set_csr(CRC_CR, BYT_SEL1);          // 00: 1Byte        01: 2Byte
    set_csr(CRC_CR, CRCVAL | CRCDINI);            // 0：Full_0 1：Full_1
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop"); asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop"); asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop"); asm volatile("nop"); asm volatile("nop");
    write_csr(CRC_DIN, 0x12345678); asm volatile("nop"); asm volatile("nop"); asm volatile("nop"); asm volatile("nop");
    CRC_RecordChk[2] = read_csr(CRC_DR);

    /*-----				Case4:Sector Test			-----*/
    Flash_Ctrl(FLASH_SEC_PP, 0x1100, 0x00);
    
    /*-- 全0扇区 --*/
    clr_csr(CRC_CR, RESINV);            // 0：正常输出   1：输出反转
    clr_csr(CRC_CR, DATINV);            // 0：输入反转   1：数据正常输入
    set_csr(CRC_CR, CRCVAL | CRCDINI);            // 0：Full_0 1：Full_1
    write_csr(CRC_BEG, 0x10);
    write_csr(CRC_CNT, 0x00);
    set_csr(CRC_CR, AUTOINT);
    while (!readbit_csr(CRC_CR, CRCDONE));
    CRC_RecordChk[0] = read_csr(CRC_DR);
    
    /*-- 全F扇区 --*/
    clr_csr(CRC_CR, RESINV);            // 0：正常输出   1：输出反转
    clr_csr(CRC_CR, DATINV);            // 0：输入反转   1：数据正常输入
    set_csr(CRC_CR, CRCVAL | CRCDINI);            // 0：Full_0 1：Full_1
    write_csr(CRC_BEG, 0x11);
    write_csr(CRC_CNT, 0x00);
    set_csr(CRC_CR, AUTOINT);
    while (!readbit_csr(CRC_CR, CRCDONE));
    CRC_RecordChk[1] = read_csr(CRC_DR);

}

void CRC_DMA_Test()
{
    DMA_InitTypeDef CRC_DMAConfig;

    CRC_DMAConfig.DMA_Mode = DMA_CRC_DIN;
    CRC_DMAConfig.DMA_Direction = DMA_Direction_Send;
    CRC_DMAConfig.DMA_Interrupt = DMA_Interrupt_Disable;
    CRC_DMAConfig.DMA_HalfInterrupt = DMA_HalfInterrupt_Disable;
    CRC_DMAConfig.DMA_LoopMode = DMA_LoopMode_Single;
    CRC_DMAConfig.DMA_DataMode = DMA_DataMode_LargeEnd;
    CRC_DMAConfig.Data_LEN = 255;
    CRC_DMAConfig.pData = CRC_Test_Arr;

    DMA_Init(DMA_Channel_0, &CRC_DMAConfig);

    CRC_Config();

    /**---      数据准备        ---**/
    for(CRC_Data_Cnt = 0; CRC_Data_Cnt<0x100;CRC_Data_Cnt++)
    {
        CRC_Test_Arr[CRC_Data_Cnt] = CRC_Data_Cnt;
    }
    /*---       Case1: 不同CRCByte对比时间        ---*/

    /*- 1Byte-*/
    clr_csr(CRC_CR, BYT_SEL1);          // 00: 1Byte        01: 2Byte
    clr_csr(CRC_CR, BYT_SEL0);          // 10: 4Byte
    set_csr(PA_OE, PA2 | PA3);
    set_csr(PA, PA2);
    set_csr(DMA0_CR, DMABSY);
    while (readbit_csr(DMA0_CR, DMABSY));
    CRC_RecordChk[0] = read_csr(CRC_DR);
    clr_csr(PA, PA2);

    /*- 2Byte-*/
    set_csr(CRC_CR, CRCVAL | CRCDINI);           // 1：启动
    clr_csr(CRC_CR, BYT_SEL1);          // 00: 1Byte        01: 2Byte
    set_csr(CRC_CR, BYT_SEL0);          // 10: 4Byte
    set_csr(PA_OE, PA2 | PA3);
    set_csr(PA, PA2);
    set_csr(DMA0_CR, DMABSY);
    while (readbit_csr(DMA0_CR, DMABSY));
    CRC_RecordChk[1] = read_csr(CRC_DR);
    clr_csr(PA, PA2);

    while (1)
    {
    	
    }
}
