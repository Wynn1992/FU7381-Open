///**
// * @copyright (C) COPYRIGHT 2026 Fortiortech Shenzhen
// * @file      interrupt.c
// * @author    Brad Yang, R&D
// * @since     2026-04-27 17:16:35
// * @date      2026-04-27 20:09:26
// * @note      Last modify author is Brad Yang, R&D
// * @version
// * <table>
// * <tr><th>Date <th>Version <th>Author <th>Description </tr>
// * </table>
// * @brief
// */
//
///******************************************************************************///Including Header Files
///******************************************************************************///Define Macro
//#define	MEPC								(0x00000341ul)
//#define	MCAUSE								(0x00000342ul)
///******************************************************************************///Define Global Symbols
///******************************************************************************///Function Subject
///******************************************************************************///Including Header Files
//#include "fu7381.h"
//#include "Uart_Test.h"
//#include "rv_imc_core.h"
//#include <stdbool.h>
///******************************************************************************///Function Subject
//uint16 Exception_Recorder;
//__attribute__((exception)) void _exception_handler(void)
//{
//	Exception_Recorder = read_csr(MCAUSE);
//	write_csr(MEPC, (Core_Testpointer + 0x04));
//	if ((Exception_Recorder & 0x0F) == 0x02)
//	{
//		set_csr(PA, PA1);
//	}
//}
//
//
//
///**
// * @brief    低于预警中断与过温中断
// *           开启低压检测中断后,MCU会对输入电压进行监测,当输入电压低于设定值，则会触发中断
// */
//__attribute__((interrupt))
//    void _interrupt_handler_0(void)         //LVW & TSD interrupt
//{
//    //  if(readbit_csr(LVSR, LVWIF))
//    //  {
//    //      clr_csr(LVSR, LVWIF);
//    //      mcFaultSource = FaultUnderVoltage;
//    //  }
//    if (readbit_csr(EXTI_TCON, TSDIF))  //TSDF
//    {
//        clr_csr(EXTI_TCON, TSDIF);
//    }
//}
//
///**
// * @brief        外部中断0
// * @brief        一般用于响应IPM的FO过流信号
// */
//__attribute__((interrupt))
//    void _interrupt_handler_1(void)         //INT0 interrupt
//{
//    if (readbit_csr(EXTI0IF, EX0IF0))   //PA0 端口外部中断 0 标志位
//    {
////      xor_csr(PA, PIN1);
//        clr_csr(EXTI0IF, EX0IF0);
//    }
////  if (readbit_csr(EXTI0IF, EX0IF1))   //PA1 端口外部中断 0 标志位
////  {
////      xor_csr(PA, PIN1);
////      clr_csr(EXTI0IF, EX0IF1);
////  }
//}
//
///**
// * @brief        外部中断1
// */
//__attribute__((interrupt))
//    void _interrupt_handler_2(void)         //INT1 interrupt
//{
//    if (readbit_csr(EXTI1IF, EX1IF0))   //PA0 端口外部中断 1 标志位
//    {
////      xor_csr(PA, PIN1);
//        clr_csr(EXTI1IF, EX1IF0);
//    }
////  if (readbit_csr(EXTI1IF, EX1IF1))   //PA1 端口外部中断 1 标志位
////  {
////      xor_csr(PA, PIN1);
////      clr_csr(EXTI1IF, EX1IF1);
////  }
//}
//
///**
// * @brief        外部中断2
// */
//__attribute__((interrupt))
//    void _interrupt_handler_3(void)         //INT2 interrupt
//{
//    if (readbit_csr(EXTI2IF, EX2IF2))   //PB2 端口外部中断 2 标志位
//    {
//        xor_csr(PA, PIN1);
//        clr_csr(EXTI2IF, EX2IF2);
//    }
//}
//
///**
// * @brief        ADC1/2中断
// */
//__attribute__((interrupt))
//    void _interrupt_handler_11(void)             //ADC1/2 interrupt
//{
//    if ((readbit_csr(ADC1_CR, ADCIF)))
//    {
//        clr_csr(ADC1_CR, ADCIF);
//    }
//    if ((readbit_csr(ADC2_CR, ADCIF)))
//    {
//        clr_csr(ADC2_CR, ADCIF);
//    }
//}
//
///**
// * @brief        DMA0/1中断
// * @brief
// */
//__attribute__((interrupt))
//    void _interrupt_handler_12(void)          //DMA0/1 interrupt
//{
//    //  DMA0
//    if (readbit_csr(DMA0_CR, DMAIF))
//    {
//        clr_csr(DMA0_CR, DMAIF);
//        set_csr(PA, PA4);
//        clr_csr(PA, PA4);
//        set_csr(DMA0_CR, DMABSY);
//    }
//    if (readbit_csr(DMA0_CR, DMAHIF))
//    {
//        clr_csr(DMA0_CR, DMAHIF);
//        set_csr(PA, PA2);
//        clr_csr(PA, PA2);
//
//    }
//    //  DMA1
//    if (readbit_csr(DMA1_CR, DMAIF))
//    {
//        clr_csr(DMA1_CR, DMAIF);
//    }
//    if (readbit_csr(DMA1_CR, DMAHIF))
//    {
//        clr_csr(DMA1_CR, DMAHIF);
//    }
//}
//
///**
// * @brief        DMA2/3中断
// */
//__attribute__((interrupt))
//    void _interrupt_handler_13(void)             //DMA2/3 interrupt
//{
//    //  DMA2
//    if (readbit_csr(DMA2_CR, DMAIF))
//    {
//        clr_csr(DMA2_CR, DMAIF);
//    }
//    if (readbit_csr(DMA2_CR, DMAHIF))
//    {
//        clr_csr(DMA2_CR, DMAHIF);
//    }
//    //  DMA3
//    if (readbit_csr(DMA3_CR, DMAIF))
//    {
//        clr_csr(DMA3_CR, DMAIF);
//    }
//    if (readbit_csr(DMA3_CR, DMAHIF))
//    {
//        clr_csr(DMA3_CR, DMAHIF);
//    }
//}
///**
// * @brief        滴答定时器，默认用于产生1ms定时间隔
// */
//__attribute__((interrupt))
//    void _interrupt_handler_15(void)         //systick interrupt
//{
//    if (readbit_csr(SYST_SR, SYSTIF))
//    {
//        clr_csr(SYST_SR, SYSTIF);
//    }
//}
//
///**
// * @brief        定时器2中断服务函数
// */
//__attribute__((interrupt))
//    void _interrupt_handler_16(void)          //TIM2 interrupt
//{
//    if (readbit_csr(TIM2_SR, T2IR))
//    {
//        clr_csr(TIM2_SR, T2IR);
//    }
//    if (readbit_csr(TIM2_SR, T2IP))
//    {
//        clr_csr(TIM2_SR, T2IP);
//    }
//    if (readbit_csr(TIM2_SR, T2IF))
//    {
//        clr_csr(TIM2_SR, T2IF);
//    }
//}
//
///**
// * @brief        定时器3中断服务函数
// * @note         本例程中用于PWM信号捕获
// */
//__attribute__((interrupt))
//    void _interrupt_handler_17(void)         //TIM3 interrupt
//{
//    if (readbit_csr(TIM3_SR, T3IR))
//    {
//        clr_csr(TIM3_SR, T3IR);
//    }
//    if (readbit_csr(TIM3_SR, T3IP))
//    {
//        clr_csr(TIM3_SR, T3IP);
//    }
//    if (readbit_csr(TIM3_SR, T3IF))
//    {
//        clr_csr(TIM3_SR, T3IF);
//    }
//}
///**
// * @brief        WWDT中断服务函数
// */
//__attribute__((interrupt))
//    void _interrupt_handler_22(void)         //WWDT interrupt
//{
//    if (readbit_csr(WWDT_SR, EWIF))
//    {
//        clr_csr(WWDT_SR, EWIF);
//        write_csr(WWDT_CR, 0x70);
//        set_csr(PA, PA7);
//        clr_csr(PA, PA7);
//    }
//}
//
///**
// * @brief        RTC中断服务函数
// */
//__attribute__((interrupt))
//    void _interrupt_handler_23(void)         //RTC interrupt
//{
//    if (readbit_csr(RTC_CR, RTCIF))
//    {
//        clr_csr(RTC_CR, RTCIF);
//    }
//}
//
///**
// * @brief        I2C中断服务函数
// */
//__attribute__((interrupt))
//    void _interrupt_handler_24(void)         //I2C interrupt
//{
//    if (readbit_csr(I2C1_SR, I2CSTA))
//    {
//        clr_csr(I2C1_SR, I2CSTA);
//    }
//
//    if (readbit_csr(I2C1_SR, I2CSTP))
//    {
//        clr_csr(I2C1_SR, I2CSTP);
//    }
//
//    if (readbit_csr(I2C1_SR, STR))
//    {
//        clr_csr(I2C1_SR, STR);
//    }
//
//    if (readbit_csr(I2C1_SR, I2CIF))
//    {
//        clr_csr(I2C1_SR, I2CIF);
//    }
//}
//
///**
// * @brief        SPI中断服务函数
// */
//__attribute__((interrupt))
//    void _interrupt_handler_25(void)         //SPI interrupt
//{
//    if (readbit_csr(SPI1_SR, SPIIF))
//    {
//        clr_csr(SPI1_SR, SPIIF);
//    }
//
//    if (readbit_csr(SPI1_SR, WCOL))
//    {
//        clr_csr(SPI1_SR, WCOL);
//    }
//
//    if (readbit_csr(SPI1_SR, MODF))
//    {
//        clr_csr(SPI1_SR, MODF);
//    }
//
//    if (readbit_csr(SPI1_SR, RXOVR))
//    {
//        clr_csr(SPI1_SR, RXOVR);
//    }
//}
//
///**
// * @brief        UART中断服务函数
// */
//uint16 UT_Test_CNT = 0;
//__attribute__((interrupt))
//    void _interrupt_handler_27(void)         //UART interrupt
//{
//    //  uint8 Rbuf;
//    if (readbit_csr(UT1_CR0, RTO))
//    {
//        clr_csr(UT1_CR0, RTO);
//        set_csr(PA, PA7);
//        clr_csr(PA, PA7);
//    }
//    if (readbit_csr(UT1_CR0, UTTI))
//    {
//        clr_csr(UT1_CR0, UTTI);
//        set_csr(PA, PA5);
//        clr_csr(PA, PA5);
//    }
//    if (readbit_csr(UT1_CR0, UTRI))
//    {
//        set_csr(PA, PA4);
//        clr_csr(PA, PA4);
//        Uart_Receive_DataCHK[(UT_Test_CNT & 0xFF)] = read_csr(UT1_DR);
//        if (readbit_csr(UT1_CR0, CHKERR))
//        {
//            set_csr(PA, PA3);
//            clr_csr(UT1_CR0, CHKERR);
//            clr_csr(PA, PA3);
//        }
//        clr_csr(UT1_CR0, UTRI);
//    }
//    //
//}
//