/**
\addtogroup EL9800_HW EL9800 Platform (Serial ESC Access)
@{
*/

/**
\file    el9800hw.c
\author EthercatSSC@beckhoff.com
\brief Implementation
Hardware access implementation for EL9800 onboard PIC18/PIC24 connected via SPI to ESC

\version 5.11

<br>Changes to version V5.10:<br>
V5.11 ECAT10: change PROTO handling to prevent compiler errors<br>
V5.11 EL9800 2: change PDI access test to 32Bit ESC access and reset AL Event mask after test even if AL Event is not enabled<br>
<br>Changes to version V5.01:<br>
V5.10 ESC5: Add missing swapping<br>
V5.10 HW3: Sync1 Isr added<br>
V5.10 HW4: Add volatile directive for direct ESC DWORD/WORD/BYTE access<br>
Add missing swapping in mcihw.c<br>
Add "volatile" directive vor dummy variables in enable and disable SyncManger functions<br>
Add missing swapping in EL9800hw files<br>
<br>Changes to version V5.0:<br>
V5.01 HW1: Invalid ESC access function was used<br>
<br>Changes to version V4.40:<br>
V5.0 ESC4: Save SM disable/Enable. Operation may be pending due to frame handling.<br>
<br>Changes to version V4.30:<br>
V4.40 : File renamed from spihw.c to el9800hw.c<br>
<br>Changes to version V4.20:<br>
V4.30 ESM: if mailbox Syncmanger is disabled and bMbxRunning is true the SyncManger settings need to be revalidate<br>
V4.30 EL9800: EL9800_x hardware initialization is moved to el9800.c<br>
V4.30 SYNC: change synchronisation control function. Add usage of 0x1C32:12 [SM missed counter].<br>
Calculate bus cycle time (0x1C32:02 ; 0x1C33:02) CalcSMCycleTime()<br>
V4.30 PDO: rename PDO specific functions (COE_xxMapping -> PDO_xxMapping and COE_Application -> ECAT_Application)<br>
V4.30 ESC: change requested address in GetInterruptRegister() to prevent acknowledge events.<br>
(e.g. reading an SM config register acknowledge SM change event)<br>
GENERIC: renamed several variables to identify used SPI if multiple interfaces are available<br>
V4.20 MBX 1: Add Mailbox queue support<br>
V4.20 SPI 1: include SPI RxBuffer dummy read<br>
V4.20 DC 1: Add Sync0 Handling<br>
V4.20 PIC24: Add EL9800_4 (PIC24) required source code<br>
V4.08 ECAT 3: The AlStatusCode is changed as parameter of the function AL_ControlInd<br>
<br>Changes to version V4.02:<br>
V4.03 SPI 1: In ISR_GetInterruptRegister the NOP-command should be used.<br>
<br>Changes to version V4.01:<br>
V4.02 SPI 1: In HW_OutputMapping the variable u16OldTimer shall not be set,<br>
otherwise the watchdog might exceed too early.<br>
<br>Changes to version V4.00:<br>
V4.01 SPI 1: DI and DO were changed (DI is now an input for the uC, DO is now an output for the uC)<br>
V4.01 SPI 2: The SPI has to operate with Late-Sample = FALSE on the Eva-Board<br>
<br>Changes to version V3.20:<br>
V4.00 ECAT 1: The handling of the Sync Manager Parameter was included according to<br>
the EtherCAT Guidelines and Protocol Enhancements Specification<br>
V4.00 APPL 1: The watchdog checking should be done by a microcontroller<br>
timer because the watchdog trigger of the ESC will be reset too<br>
if only a part of the sync manager data is written<br>
V4.00 APPL 4: The EEPROM access through the ESC is added

*/


/*--------------------------------------------------------------------------------------
------
------    Includes
------
--------------------------------------------------------------------------------------*/
#include "ecat_def.h"
#if EL9800_HW
#include "SPI.h"

#include "ecatslv.h"

#define    _EL9800HW_ 1
#include "el9800hw.h"
#undef    _EL9800HW_
/* ECATCHANGE_START(V5.11) ECAT10*/
/*remove definition of _EL9800HW_ (#ifdef is used in el9800hw.h)*/
/* ECATCHANGE_END(V5.11) ECAT10*/

#include "ecatappl.h"
//#include "system.h"

#include <Myproject.h>

/*--------------------------------------------------------------------------------------
------
------    internal Types and Defines
------
--------------------------------------------------------------------------------------*/

typedef union
{
	unsigned short Word;
	unsigned char Byte[2];
} UBYTETOWORD;

typedef union
{
	UINT8 Byte[2];
	UINT16 Word;
}
UALEVENT;

/*-----------------------------------------------------------------------------------------
------
------    SPI defines/macros
------
-----------------------------------------------------------------------------------------*/
#define SPI_DEACTIVE                    1
#define SPI_ACTIVE                        0


#if INTERRUPTS_SUPPORTED
/*-----------------------------------------------------------------------------------------
------
------    Global Interrupt setting
------
-----------------------------------------------------------------------------------------*/

#define DISABLE_GLOBAL_INT           	clr_csr(MIE, IRQ_EN) //	  __disable_irq()
#define ENABLE_GLOBAL_INT           	set_csr(MIE, IRQ_EN) //	  __enable_irq()
#define    DISABLE_AL_EVENT_INT           DISABLE_GLOBAL_INT
#define    ENABLE_AL_EVENT_INT            ENABLE_GLOBAL_INT



/*-----------------------------------------------------------------------------------------
------
------    ESC Interrupt
------
-----------------------------------------------------------------------------------------*/
#if AL_EVENT_ENABLED
#define    INIT_ESC_INT           INT0_Init(); // EXTI8_Configuration();
#define    EcatIsr                _interrupt_handler_1 // EXTI9_5_IRQHandler
#define    ACK_ESC_INT         	  clr_csr(TCON, IF0); // EXTI_ClearITPendingBit(EXTI_Line8);

#endif //#if AL_EVENT_ENABLED

/*-----------------------------------------------------------------------------------------
------
------    SYNC0 Interrupt
------
-----------------------------------------------------------------------------------------*/
#if 0//DC_SUPPORTED && _STM32_IO8
#define    INIT_SYNC0_INT                 INT1_Init(); //  EXTI0_Configuration();		//EXTI1_Configuration--EXTI0_Configuration
#define    Sync0Isr                       _interrupt_handler_2 // EXTI0_IRQHandler // primary interrupt vector name
#define    DISABLE_SYNC0_INT              clr_csr(PIE, EX1); // NVIC_DisableIRQ(EXTI0_IRQn);	  // {(_INT3IE)=0;}//disable interrupt source INT3
#define    ENABLE_SYNC0_INT               set_csr(PIE, EX1); //NVIC_EnableIRQ(EXTI0_IRQn);	// {(_INT3IE) = 1;} //enable interrupt source INT3
#define    ACK_SYNC0_INT                  clr_csr(GPIF, P10IF); // EXTI_ClearITPendingBit(EXTI_Line0);//  {(SYNC0_INT_REQ) = 0;}


/*ECATCHANGE_START(V5.10) HW3*/

#define    INIT_SYNC1_INT                  ; //EXTI1_Configuration();
//#define    Sync1Isr                        _interrupt_handler_2 //	EXTI1_IRQHandler
#define    DISABLE_SYNC1_INT               clr_csr(PIE, EX1); //  NVIC_DisableIRQ(EXTI1_IRQn);// {(_INT4IE)=0;}//disable interrupt source INT4
#define    ENABLE_SYNC1_INT                set_csr(PIE, EX1); // NVIC_EnableIRQ(EXTI1_IRQn); //{(_INT4IE) = 1;} //enable interrupt source INT4
#define    ACK_SYNC1_INT                   clr_csr(GPIF, P11IF); //	 EXTI_ClearITPendingBit(EXTI_Line1);// {(SYNC1_INT_REQ) = 0;}

/*ECATCHANGE_END(V5.10) HW3*/

#endif //#if DC_SUPPORTED && _STM32_IO8

#endif	//#if INTERRUPTS_SUPPORTED
/*-----------------------------------------------------------------------------------------
------
------    Hardware timer
------
-----------------------------------------------------------------------------------------*/
#if 0//_STM32_IO8
#if ECAT_TIMER_INT
#define ECAT_TIMER_INT_STATE
#define ECAT_TIMER_ACK_INT        		clr_csr(DRV1_SR, SYSTIF); // TIM_ClearITPendingBit(TIM2 , TIM_FLAG_Update);
#define    TimerIsr                    	//_interrupt_handler_10 // TIM2_IRQHandler //	SysTick_Handler//
#define    ENABLE_ECAT_TIMER_INT        set_csr(DRV1_SR , SYSTIE); // NVIC_EnableIRQ(TIM2_IRQn) ;	//SysTick->CTRL |= SysTick_CTRL_TICKINT_Msk;//NVIC_EnableIRQ(TIM2_IRQn) ;
#define    DISABLE_ECAT_TIMER_INT       clr_csr(DRV1_SR , SYSTIE); // NVIC_DisableIRQ(TIM2_IRQn) ;//SysTick->CTRL &= ~SysTick_CTRL_TICKINT_Msk;//NVIC_DisableIRQ(SysTick_IRQn/*TIM2_IRQn*/) ;

#define INIT_ECAT_TIMER            Timer_1ms_Init(); // TIM_Configuration(10) ;  // SysTick_Config(SystemCoreClock/1000);

#define STOP_ECAT_TIMER          clr_csr(DRV1_SR , SYSTIE); // DISABLE_ECAT_TIMER_INT;//disable timer interrupt

#define START_ECAT_TIMER         set_csr(DRV1_SR , SYSTIE);// ENABLE_ECAT_TIMER_INT


#else    //#if ECAT_TIMER_INT

#define INIT_ECAT_TIMER      		TIM_Configuration(10) //SysTick_Config(SystemCoreClock/1000);

#define STOP_ECAT_TIMER              TIM_Cmd(TIM2, DISABLE);	// SysTick->CTRL  &=  ~SysTick_CTRL_ENABLE_Msk;

#define START_ECAT_TIMER              TIM_Cmd(TIM2, ENABLE);// SysTick->CTRL  |=  SysTick_CTRL_ENABLE_Msk;

#endif //#else #if ECAT_TIMER_INT

#elif _STM32_IO4

#if 0//!ECAT_TIMER_INT
#define    ENABLE_ECAT_TIMER_INT       NVIC_EnableIRQ(TIM2_IRQn) ;	// SysTick->CTRL |= SysTick_CTRL_TICKINT_Msk;//
#define    DISABLE_ECAT_TIMER_INT      NVIC_DisableIRQ(TIM2_IRQn) ;//SysTick->CTRL &= ~SysTick_CTRL_TICKINT_Msk;//
#define INIT_ECAT_TIMER               TIM_Configuration(10) ;//	SysTick_Config(SystemCoreClock/1000);//
#define STOP_ECAT_TIMER              	TIM_Cmd(TIM2, DISABLE);//	SysTick->CTRL  &=  ~SysTick_CTRL_ENABLE_Msk; //
#define START_ECAT_TIMER           		TIM_Cmd(TIM2, ENABLE);	//	SysTick->CTRL  |=  SysTick_CTRL_ENABLE_Msk; //

#else    //#if !ECAT_TIMER_INT

#warning "define Timer Interrupt Macros"

#endif //#else #if !ECAT_TIMER_INT
#endif //#elif _STM32_IO4

/*-----------------------------------------------------------------------------------------
------
------    Configuration Bits
------
-----------------------------------------------------------------------------------------*/

/*-----------------------------------------------------------------------------------------
------
------    LED defines
------
-----------------------------------------------------------------------------------------*/
#if _STM32_IO8
// EtherCAT Status LEDs -> StateMachine
#define LED_ECATGREEN
#define LED_ECATRED
#endif //_STM32_IO8


/*--------------------------------------------------------------------------------------
------
------    internal Variables
------
--------------------------------------------------------------------------------------*/
UALEVENT EscALEvent;            //contains the content of the ALEvent register (0x220), this variable is updated on each Access to the Esc

/*--------------------------------------------------------------------------------------
------
------    internal functions
------
--------------------------------------------------------------------------------------*/

/////////////////////////////////////////////////////////////////////////////////////////
/**
\brief The function addresses the EtherCAT ASIC via SPI for a following SPI access.
*////////////////////////////////////////////////////////////////////////////////////////
static void AddressingEsc(UINT16 Address, UINT8 Command)
{
	UBYTETOWORD tmp;
	VARVOLATILE UINT8 dummy;
	tmp.Word = (Address << 3) | Command;
	/* select the SPI */
	SELECT_SPI;


	/* there have to be at least 15 ns after the SPI1_SEL signal was active (0) before
	the transmission shall be started */
	/* send the first address/command byte to the ESC */

	dummy = WR_CMD(tmp.Byte[1]);

	/* send the second address/command byte to the ESC */

	dummy = WR_CMD(tmp.Byte[0]);
	(void)dummy;

	/* if the SPI transmission rate is higher than 15 MBaud, the Busy detection shall be
	done here */
}

/////////////////////////////////////////////////////////////////////////////////////////
/**
\param Address     EtherCAT ASIC address ( upper limit is 0x1FFF )    for access.
\param Command    ESC_WR performs a write access; ESC_RD performs a read access.

\brief The function addresses the EtherCAT ASIC via SPI for a following SPI access.
Shall be implemented if interrupts are supported else this function is equal to "AddressingEsc()"
*////////////////////////////////////////////////////////////////////////////////////////
#define ISR_AddressingEsc AddressingEsc



/////////////////////////////////////////////////////////////////////////////////////////
/**
\brief  The function operates a SPI access without addressing.

The first two bytes of an access to the EtherCAT ASIC always deliver the AL_Event register (0x220).
It will be saved in the global "EscALEvent"
*////////////////////////////////////////////////////////////////////////////////////////
static void GetInterruptRegister(void)
{

#if AL_EVENT_ENABLED
	DISABLE_AL_EVENT_INT;
#endif

	/* select the SPI */
	SELECT_SPI;

	HW_EscRead((MEM_ADDR *) & EscALEvent.Word, 0x220, 2);
	/* if the SPI transmission rate is higher than 15 MBaud, the Busy detection shall be
	done here */

	DESELECT_SPI;
#if AL_EVENT_ENABLED
	ENABLE_AL_EVENT_INT;
#endif
}

/////////////////////////////////////////////////////////////////////////////////////////
/**
\brief  The function operates a SPI access without addressing.
Shall be implemented if interrupts are supported else this function is equal to "GetInterruptRegsiter()"

The first two bytes of an access to the EtherCAT ASIC always deliver the AL_Event register (0x220).
It will be saved in the global "EscALEvent"
*////////////////////////////////////////////////////////////////////////////////////////
#if INTERRUPTS_SUPPORTED
static void ISR_GetInterruptRegister(void)
{
	/* SPI should be deactivated to interrupt a possible transmission */
	DESELECT_SPI;

	/* select the SPI */
	SELECT_SPI;

#if ECAT_SPI_DMA_BUGFIX_ENABLED > 0

	UINT16 i = 2;
	UINT8 data = 0;

	UINT8 * pTmpData = (UINT8 *) & EscALEvent.Word;

	/* send the address and command to the ESC */
	ISR_AddressingEsc(0x220, ESC_RD);

	/* loop for all bytes to be read */
	while (i-- > 0)
	{
		if (i == 0)
		{
			/* when reading the last byte the DI pin shall be 1 */
			data = 0xFF;
		}

#if ECAT_SPI_DMA_BUGFIX_ENABLED > 0
		clr_csr(SPI1_SR, SPIIF);
#endif
		*pTmpData++ = WR_CMD(data);
	}
#else
	HW_EscReadIsr((MEM_ADDR *) & EscALEvent.Word, 0x220, 2);
#endif // #if ECAT_SPI_DMA_BUGFIX_ENABLED > 0

	/* there has to be at least 15 ns + CLK/2 after the transmission is finished
	before the SPI1_SEL signal shall be 1 */
	DESELECT_SPI;
}
#else
#define ISR_GetInterruptRegister GetInterruptRegister
#endif //#else #if INTERRUPTS_SUPPORTED

/*--------------------------------------------------------------------------------------
------
------    exported hardware access functions
------
--------------------------------------------------------------------------------------*/

/////////////////////////////////////////////////////////////////////////////////////////
/**
\return     0 if initialization was successful

\brief    This function intialize the Process Data Interface (PDI) and the host controller.
*////////////////////////////////////////////////////////////////////////////////////////
UINT8 HW_Init(void)
{
	UINT32 intMask;
	UINT8 intCounter = 0;
	
	/*initialize the led and switch port*/
	//	GPIO_Config();
	/* initialize the SSP registers for the ESC SPI */
	//	SPI_Init();
	SPI_ECAT_Init();
	
#if ECAT_SPI_DMA_ENABLED
	SPI_DMA_Init();
#endif
	do
	{
		intMask = 0x12345678;
		HW_EscWriteDWord(intMask, ESC_AL_EVENTMASK_OFFSET);	// 写 波形为 00010000/00100100 (0x204<<3 | 0x04) / 10010011 (0X93)(3Byte) | addr+1 0x205
		intMask = 0;
		HW_EscReadDWord(intMask, ESC_AL_EVENTMASK_OFFSET);	// 读 波形为 00010000/00100010 (0x204<<3 | 0x02) / 11111111 (0XFF)(3Byte) | addr+1 0x205

		if (intCounter++ > 5) // 超时检测
		{
			return 1;
		}
	}
	//	while (1);
	while (intMask != 0x12345678);

	intMask = 0x00;
	HW_EscWriteDWord(intMask, ESC_AL_EVENTMASK_OFFSET);

	return 0;
}


/////////////////////////////////////////////////////////////////////////////////////////
/**
\brief    This function shall be implemented if hardware resources need to be release
when the sample application stops
*////////////////////////////////////////////////////////////////////////////////////////
void SPI_DMA_Init(void)
{
	// Read
	write_csr(ESCRD_DMA_CR, DMA_SPI1_Read);
	write_csr(ESCRD_DMA_LEN, 0);
//	write_csr(ESCRD_DMA_BA, aPdOutputData);
	clr_csr(ESCRD_DMA_CR, DMAEN);
	
	// Write
	write_csr(ESCWR_DMA_CR, DMA_SPI1_Send);
	write_csr(ESCWR_DMA_LEN, 0);
	write_csr(ESCWR_DMA_BA, aPdInputData);
	clr_csr(ESCWR_DMA_CR, DMAEN);
}


/////////////////////////////////////////////////////////////////////////////////////////
/**
\brief    This function shall be implemented if hardware resources need to be release
when the sample application stops
*////////////////////////////////////////////////////////////////////////////////////////
void HW_Release(void)
{

}

/////////////////////////////////////////////////////////////////////////////////////////
/**
\return    first two Bytes of ALEvent register (0x220)

\brief  This function gets the current content of ALEvent register
*////////////////////////////////////////////////////////////////////////////////////////
UINT16 HW_GetALEventRegister(void)
{
	GetInterruptRegister();
	return EscALEvent.Word;
}
#if INTERRUPTS_SUPPORTED
/////////////////////////////////////////////////////////////////////////////////////////
/**
\return    first two Bytes of ALEvent register (0x220)

\brief  The SPI PDI requires an extra ESC read access functions from interrupts service routines.
The behaviour is equal to "HW_GetALEventRegister()"
*////////////////////////////////////////////////////////////////////////////////////////
#if _STM32_IO4  && AL_EVENT_ENABLED
/* the pragma interrupt_level is used to tell the compiler that these functions will not
be called at the same time from the main function and the interrupt routine */
//#pragma interrupt_level 1
#endif
UINT16 HW_GetALEventRegister_Isr(void)
{
	ISR_GetInterruptRegister();
	return EscALEvent.Word;
}
#endif


#if UC_SET_ECAT_LED
/////////////////////////////////////////////////////////////////////////////////////////
/**
\param RunLed            desired EtherCAT Run led state
\param ErrLed            desired EtherCAT Error led state

\brief    This function updates the EtherCAT run and error led
*////////////////////////////////////////////////////////////////////////////////////////
void HW_SetLed(UINT8 RunLed, UINT8 ErrLed)
{
#if _STM32_IO8
	//     LED_ECATGREEN = RunLed;
	//      LED_ECATRED   = ErrLed;
#endif
}
#endif //#if UC_SET_ECAT_LED
/////////////////////////////////////////////////////////////////////////////////////////
/**
\param pData        Pointer to a byte array which holds data to write or saves read data.
\param Address     EtherCAT ASIC address ( upper limit is 0x1FFF )    for access.
\param Len            Access size in Bytes.

\brief  This function operates the SPI read access to the EtherCAT ASIC.
*////////////////////////////////////////////////////////////////////////////////////////
void HW_EscRead(MEM_ADDR * pData, UINT16 Address, UINT16 Len)
{
	while (mcFocCtrl.Timer1msCount >= MAX1MSDELAY)
	{
		Delay_us(50);
	}
#if ECAT_SPI_DMA_GEN_ENABLED > 0
	HW_EscReadIsr(pData, Address, Len);
	
#else
	
	/* HBu 24.01.06: if the SPI will be read by an interrupt routine too the
	mailbox reading may be interrupted but an interrupted
	reading will remain in a SPI transmission fault that will
	reset the internal Sync Manager status. Therefore the reading
	will be divided in 1-byte reads with disabled interrupt */
	UINT16 i = Len;
	UINT8 * pTmpData = (UINT8 *) pData;

	/* loop for all bytes to be read */
	while (i-- > 0)
	{
#if AL_EVENT_ENABLED
		/* the reading of data from the ESC can be interrupted by the
		AL Event ISR, in that case the address has to be reinitialized,
		in that case the status flag will indicate an error because
		the reading operation was interrupted without setting the last
		sent byte to 0xFF */
		DISABLE_AL_EVENT_INT;
#endif
		
		AddressingEsc(Address, ESC_RD);
		
#if ECAT_SPI_DMA_BUGFIX_ENABLED > 0
		clr_csr(SPI1_SR, SPIIF);
#endif

		/* when reading the last byte the DI pin shall be 1 */
		*pTmpData++ = WR_CMD(0xFF);

		/* enable the ESC interrupt to get the AL Event ISR the chance to interrupt,
		if the next byte is the last the transmission shall not be interrupted,
		otherwise a sync manager could unlock the buffer, because the last was
		read internally */
#if AL_EVENT_ENABLED
		ENABLE_AL_EVENT_INT;
#endif
		/* there has to be at least 15 ns + CLK/2 after the transmission is finished
		before the SPI1_SEL signal shall be 1 */
		DESELECT_SPI;
		/* next address */
		Address++;
	}
	
#endif // #if ECAT_SPI_DMA_GEN_ENABLED > 0
}
#if INTERRUPTS_SUPPORTED
/////////////////////////////////////////////////////////////////////////////////////////
/**
\param pData        Pointer to a byte array which holds data to write or saves read data.
\param Address     EtherCAT ASIC address ( upper limit is 0x1FFF )    for access.
\param Len            Access size in Bytes.

\brief  The SPI PDI requires an extra ESC read access functions from interrupts service routines.
The behaviour is equal to "HW_EscRead()"
*////////////////////////////////////////////////////////////////////////////////////////
#if _STM32_IO4  && AL_EVENT_ENABLED
/* the pragma interrupt_level is used to tell the compiler that these functions will not
be called at the same time from the main function and the interrupt routine */
//#pragma interrupt_level 1
#endif
void HW_EscReadIsr(MEM_ADDR * pData, UINT16 Address, UINT16 Len)
{
#if ECAT_SPI_DMA_ENABLED
	HW_EscReadDMA(aPdOutputData, Address, Len);
	HW_EscDMAEnd();
	
#if ECAT_SPI_READNOWAIT_ENABLED > 0
#if ECAT_SPI_DMA_BUGFIX_ENABLED > 0
	memcpy((UINT8 *)pData, (UINT8 *)aPdOutputData + 3, Len);
#else
	memcpy((UINT8 *) pData, (UINT8 *) aPdOutputData + 2, Len);
#endif
#else
#if ECAT_SPI_DMA_BUGFIX_ENABLED > 0
	memcpy((UINT8 *)pData, (UINT8 *)aPdOutputData + 4, Len);
#else
	memcpy((UINT8 *) pData, (UINT8 *) aPdOutputData + 3, Len);
#endif
#endif // #if ECAT_SPI_READNOWAIT_ENABLED > 0
	
#else
	UINT16 i = Len;
	UINT8 data = 0;

	UINT8 * pTmpData = (UINT8 *) pData;
	
	/* send the address and command to the ESC */
	ISR_AddressingEsc(Address, ESC_RD);
	
	/* loop for all bytes to be read */
	while (i-- > 0)
	{
		if (i == 0)
		{
			/* when reading the last byte the DI pin shall be 1 */
			data = 0xFF;
		}
		
#if ECAT_SPI_DMA_BUGFIX_ENABLED > 0
		clr_csr(SPI1_SR, SPIIF);
#endif
		*pTmpData++ = WR_CMD(data);
	}

	/* there has to be at least 15 ns + CLK/2 after the transmission is finished
	before the SPI1_SEL signal shall be 1 */
	DESELECT_SPI;

#endif // #if ECAT_SPI_DMA_ENABLED
}
#endif //#if INTERRUPTS_SUPPORTED


/////////////////////////////////////////////////////////////////////////////////////////
/**
\param pData        Pointer to a byte array which holds data to write or saves read data.
\param Address     EtherCAT ASIC address ( upper limit is 0x1FFF )    for access.
\param Len            Access size in Bytes.

\brief  The SPI PDI read data by DMA.
		This function does not DESELECT_SPI.
*////////////////////////////////////////////////////////////////////////////////////////
void HW_EscReadDMA(MEM_ADDR * pData, UINT16 Address, UINT16 Len)
{
	UBYTETOWORD tmp;
	UINT16 rdLen = Len;
	UINT8 * pTmpData = (UINT8 *) aPdInputData;
	
	SELECT_SPI;
#if ECAT_SPI_READNOWAIT_ENABLED > 0
	tmp.Word = (Address << 3) | ESC_RD;
	memset(pTmpData + 2, 0, Len - 1);
	rdLen = Len + 1;
#else
	tmp.Word = (Address << 3) | ESC_RD_WAIT;
	memset(pTmpData + 3, 0, Len - 1);
	pTmpData[2] = 0xFF;
	rdLen = Len + 2;
#endif // #if ECAT_SPI_READNOWAIT_ENABLED > 0

	pTmpData[0] = tmp.Byte[1];
	pTmpData[1] = tmp.Byte[0];
	
#if ECAT_SPI_DMA_BUGFIX_ENABLED > 0
	rdLen++; // 7502B的SPI读有bug，暂时用多读一个byte来规避
#endif	
	/* when reading the last byte the DI pin shall be 1 */
	*(pTmpData + rdLen) = 0xFF;
	
#if ECAT_SPI_DMA_BUGFIX_ENABLED > 0
	//	clr_csr(SPI1_SR, SPIIF); // 需加上这句，不然读到的数据会错位1 byte
#endif
	
	write_csr(ESCRD_DMA_LEN, rdLen);
	write_csr(ESCWR_DMA_LEN, rdLen);
	
	write_csr(ESCRD_DMA_BA, pData);
	set_csr(ESCRD_DMA_CR, DMAEN);
	
	write_csr(ESCWR_DMA_BA, aPdInputData);
	set_csr(ESCWR_DMA_CR, DMAEN);
	
	set_csr(ESCWR_DMA_CR, DMABSY);
	set_csr(ESCRD_DMA_CR, DMABSY); // 读busy需放在写busy之后
	
}


/////////////////////////////////////////////////////////////////////////////////////////
/**
\brief  The function ends SPI PDI by pulling NSS high.
*////////////////////////////////////////////////////////////////////////////////////////
void HW_EscDMAEnd(void)
{
	UINT16 TmpData = 65535;
	if (mcFaultSource != FaultECatTimeOut)
	{
		while (TmpData-- > 1)
		{
			if (!(readbit_csr(ESCWR_DMA_CR, DMABSY) || readbit_csr(ESCRD_DMA_CR, DMABSY) || readbit_csr(SPI1_SR, SPIBSY)))
			{
#if !ECAT_SPI_DMA_BUGFIX_ENABLED
				clr_csr(SPI1_SR, SPIIF); // 需加上这句，不然读到的数据会错位1 byte
#endif			
				break;
			}
		}
		if (TmpData <= 1)
		{
			mcFaultSource = FaultECatTimeOut;
			FaultProcess();
		}
		clr_csr(ESCRD_DMA_CR, DMAEN);
		clr_csr(ESCWR_DMA_CR, DMAEN);
	}

	DESELECT_SPI;
}

/////////////////////////////////////////////////////////////////////////////////////////
/**
\param pData        Pointer to a byte array which holds data to write or saves write data.
\param Address     EtherCAT ASIC address ( upper limit is 0x1FFF )    for access.
\param Len            Access size in Bytes.

\brief  This function operates the SPI write access to the EtherCAT ASIC.
*////////////////////////////////////////////////////////////////////////////////////////
void HW_EscWrite(MEM_ADDR * pData, UINT16 Address, UINT16 Len)
{
	while (mcFocCtrl.Timer1msCount >= MAX1MSDELAY)
	{
		Delay_us(50);
	}
#if ECAT_SPI_DMA_GEN_ENABLED > 0
	HW_EscWriteIsr(pData, Address, Len);
	
#else
	UINT16 i = Len;
	VARVOLATILE UINT8 dummy;

	UINT8 * pTmpData = (UINT8 *) pData;

	/* loop for all bytes to be written */
	while (i-- > 0)
	{
#if AL_EVENT_ENABLED
		/* the reading of data from the ESC can be interrupted by the
		AL Event ISR, so every byte will be written separate */
		DISABLE_AL_EVENT_INT;
#endif
		
		/* HBu 24.01.06: wrong parameter ESC_RD */
		AddressingEsc(Address, ESC_WR);
		
#if ECAT_SPI_DMA_BUGFIX_ENABLED > 0
		clr_csr(SPI1_SR, SPIIF);
#endif

		/* enable the ESC interrupt to get the AL Event ISR the chance to interrupt */
		/* SPI1_BUF must be read, otherwise the module will not transfer the next received data from SPIxSR to SPIxRXB.*/
		dummy = WR_CMD(*pTmpData++);
		(void)dummy;

#if AL_EVENT_ENABLED
		ENABLE_AL_EVENT_INT;
#endif

		DESELECT_SPI;
		/* next address */
		Address++;
	}

#endif // #if ECAT_SPI_DMA_GEN_ENABLED > 0
}
#if INTERRUPTS_SUPPORTED
/////////////////////////////////////////////////////////////////////////////////////////
/**
\param pData        Pointer to a byte array which holds data to write or saves write data.
\param Address     EtherCAT ASIC address ( upper limit is 0x1FFF )    for access.
\param Len            Access size in Bytes.

\brief  The SPI PDI requires an extra ESC write access functions from interrupts service routines.
The behaviour is equal to "HW_EscWrite()"
*////////////////////////////////////////////////////////////////////////////////////////
#if _STM32_IO4  && AL_EVENT_ENABLED
/* the pragma interrupt_level is used to tell the compiler that these functions will not
be called at the same time from the main function and the interrupt routine */
//#pragma interrupt_level 1
#endif
void HW_EscWriteIsr(MEM_ADDR * pData, UINT16 Address, UINT16 Len)
{
#if ECAT_SPI_DMA_ENABLED
	memcpy((UINT8 *)aPdInputData + 2, (UINT8 *)pData, Len);
	HW_EscWriteDMA(aPdInputData, Address, Len);
	HW_EscDMAEnd();
#else
	UINT16 i = Len;
	VARVOLATILE UINT16 dummy;
	UINT8 * pTmpData = (UINT8 *) pData;

	/* send the address and command to the ESC */
	ISR_AddressingEsc(Address, ESC_WR);
	
	/* loop for all bytes to be written */
	while (i-- > 0)
	{
#if ECAT_SPI_DMA_BUGFIX_ENABLED > 0
		clr_csr(SPI1_SR, SPIIF);
#endif
		/* start transmission */
		dummy = WR_CMD(*pTmpData);
		(void)dummy;
		/* increment data pointer */
		pTmpData++;
	}

	/* there has to be at least 15 ns + CLK/2 after the transmission is finished
	before the SPI1_SEL signal shall be 1 */
	DESELECT_SPI;

#endif
}
#endif //#if INTERRUPTS_SUPPORTED

/////////////////////////////////////////////////////////////////////////////////////////
/**
\param pData        Pointer to a byte array which holds data to write or saves write data.
\param Address     EtherCAT ASIC address ( upper limit is 0x1FFF )    for access.
\param Len            Access size in Bytes.

\brief  The SPI PDI write data by DMA.
		This function does not DESELECT_SPI.
*////////////////////////////////////////////////////////////////////////////////////////
void HW_EscWriteDMA(MEM_ADDR * pData, UINT16 Address, UINT16 Len)
{
	UBYTETOWORD tmp;
	UINT8 * pTmpData = (UINT8 *) pData;
	
	tmp.Word = (Address << 3) | ESC_WR;
	
	pTmpData[0] = tmp.Byte[1];
	pTmpData[1] = tmp.Byte[0];

	SELECT_SPI;
	
#if ECAT_SPI_DMA_BUGFIX_ENABLED
	write_csr(ESCWR_DMA_BA, pData);
	write_csr(ESCWR_DMA_LEN, Len + 1);
	set_csr(ESCWR_DMA_CR, DMAEN);
	set_csr(ESCWR_DMA_CR, DMABSY);
#else
	write_csr(ESCRD_DMA_BA, aPdOutputData);
	write_csr(ESCRD_DMA_LEN, Len + 1);
	set_csr(ESCRD_DMA_CR, DMAEN);

	write_csr(ESCWR_DMA_BA, pData);
	write_csr(ESCWR_DMA_LEN, Len + 1);
	set_csr(ESCWR_DMA_CR, DMAEN);

	set_csr(ESCWR_DMA_CR, DMABSY);
	set_csr(ESCRD_DMA_CR, DMABSY);
#endif
}

#if BOOTSTRAPMODE_SUPPORTED
/////////////////////////////////////////////////////////////////////////////////////////
/**
\brief    This function resets the hardware
*////////////////////////////////////////////////////////////////////////////////////////

void HW_RestartTarget(void)
{
}
#endif

#if ESC_EEPROM_EMULATION
/////////////////////////////////////////////////////////////////////////////////////////
/**
\return     0 if reload was successful

\brief    This function is called when the master has request an EEPROM reload during EEPROM emulation

*////////////////////////////////////////////////////////////////////////////////////////
UINT16 HW_EepromReload(void)
{
	return 0;
}
#endif

#if 0//AL_EVENT_ENABLED
/////////////////////////////////////////////////////////////////////////////////////////
/**
\brief    Interrupt service routine for the PDI interrupt from the EtherCAT Slave Controller
*////////////////////////////////////////////////////////////////////////////////////////

#if _STM32_IO4
/* the pragma interrupt_level is used to tell the compiler that these functions will not
be called at the same time from the main function and the interrupt routine */
//#pragma interrupt_level 1

//interrupt
//void HWISR_EcatIsr(void)
void EcatIsr(void)
#else
void EcatIsr(void)		//void __attribute__ ((__interrupt__, no_auto_psv)) EscIsr(void)
#endif
{
	PDI_Isr();

	/* reset the interrupt flag */
	ACK_ESC_INT;
}
#endif     // AL_EVENT_ENABLED







#if 0//DC_SUPPORTED&& _STM32_IO8
/////////////////////////////////////////////////////////////////////////////////////////
/**
\brief    Interrupt service routine for the interrupts from SYNC0
*////////////////////////////////////////////////////////////////////////////////////////

void Sync0Isr(void)
{
	Sync0_Isr();
	/* reset the interrupt flag */

	ACK_SYNC0_INT;
}
/*ECATCHANGE_START(V5.10) HW3*/
/////////////////////////////////////////////////////////////////////////////////////////
/**
\brief    Interrupt service routine for the interrupts from SYNC1
*////////////////////////////////////////////////////////////////////////////////////////

void Sync1Isr(void)
{
	Sync1_Isr();
	/* reset the interrupt flag */

	ACK_SYNC1_INT;
}
/*ECATCHANGE_END(V5.10) HW3*/
#endif

#if 0//_STM32_IO8 //&& ECAT_TIMER_INT
// Timer 2 ISR (0.1ms)
void TimerIsr(void)	// 250us
{
	DISABLE_ESC_INT();

	if (TIM_GetITStatus(TIM2, TIM_IT_Update) == SET)
	{
		GPIO_SetBits(GPIOA, GPIO_Pin_2);

		if (TIM_GetFlagStatus(TIM2, TIM_FLAG_Trigger) == SET)
			//		if(GPIO_ReadInputDataBit(GPIOA,GPIO_Pin_0) == 0)
		{
			PDI_Isr();
			//			ECAT_Application();

			//			Sync0_Isr();

			TIM_ClearFlag(TIM2, TIM_FLAG_Trigger);
		}



		//		ECAT_CheckTimer();

		GPIO_ResetBits(GPIOA, GPIO_Pin_2);

		TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
	}

	ENABLE_ESC_INT();
}

#endif

#endif //#if EL9800_HW
/** @} */




