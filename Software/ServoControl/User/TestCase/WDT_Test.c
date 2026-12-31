/**
 * @copyright (C) COPYRIGHT 2026 Fortiortech Shenzhen
 * @file      WDT_Test.c
 * @author    Brad Yang, R&D
 * @since     2026-05-08 14:16:14
 * @date      2026-05-08 18:08:43
 * @note      Last modify author is Brad Yang, R&D
 * @version
 * <table>
 * <tr><th>Date <th>Version <th>Author <th>Description </tr>
 * </table>
 * @brief
 */

/******************************************************************************///Including Header Files
#include "WDT_Test.h"
/******************************************************************************///Define Macro
/******************************************************************************///Define Global Symbols
/******************************************************************************///Function Subject
void WWDT_Refresh(WWDT_InitTypeDef g_WWDT_Handle)
{
        //喂狗
        write_csr(WWDT_CR, g_WWDT_Handle.PreReload);
}

/**
 * @brief      WWDT初始化
 * 该函数为WDWT初始化操作函数, 用户仅需向该函数传入窗口看门狗重载值即可, 窗口看门狗的使能、重载值装载由该函数完成
 *
 * @param[in]  g_WWDT_Handle     窗口看门狗初始化配置结构体
 */

void WWDT_Init(WWDT_InitTypeDef g_WWDT_Handle)
{
    //窗口看门狗窗口值
    write_csr(WWDT_CFR, (g_WWDT_Handle.WindowReload & 0x7F));
    //窗口看门狗复位值
    write_csr(WWDT_CR, (g_WWDT_Handle.PreReload & 0x7F));
    //窗口看门狗中断配置
    set_csr(WWDT_CFR,(g_WWDT_Handle.InterruptSwtich));
    set_csr(WWDT_CFR,(g_WWDT_Handle.ClkSourceSel));
//  set_csr(WWDT_CFR, WWDTIE);
    //窗口看门狗分频系数配置
    set_csr(WWDT_CFR, (g_WWDT_Handle.Prescale));
    //窗口看门狗使能
    set_csr(WWDT_CR, WWDTSTA);
}

uint32 Check_WWDT_Register;
volatile uint8 WWDT_CNT_R;
void WWDT_Test()
{
    WWDT_InitTypeDef WWDT_Configuration;
    
//    set_csr(MIE, IRQ_EN);
    clr_csr(RST_CR, 0x01);
    set_csr(PA_OE, 0xff);
    set_csr(PA, PIN0);
//    Delay_ms(300);
    WWDT_Configuration.WindowReload = 0x50;
    WWDT_Configuration.PreReload = 0xFF;
    WWDT_Configuration.InterruptSwtich = WWDTIE;
    WWDT_Configuration.Prescale = WWDTPSC1 | WWDTPSC0;

    WWDT_Init(WWDT_Configuration);
    
    
//    while (WWDT_CNT_R != 0xFD)
//    {
//      WWDT_CNT_R = read_csr(WWDT_CR);
//    }
    set_csr(PA, PIN1);
    Delay_ms(1);
    write_csr(WWDT_CR, 0x70);
    set_csr(PA, PIN2);

    while (1)
    {
        Check_WWDT_Register = read_csr(WWDT_CFR);

//      clr_csr(PC, PIN1);
//      asm volatile("nop");
    }
}

void IWDT_Test()
{
    uint8 IWDT_Regsister_Record;
    set_csr(PA_OE, 0xFC);
    
    /*--启动--*/
    write_csr(IWDT_KR, 0x5555);
    write_csr(IWDT_KR, 0xCCCC);
    /*--设定复位值--*/
    write_csr(IWDT_KR, 0x5555);
    write_csr(IWDT_REL, 0xFE);
    write_csr(IWDT_KR, 0xAAAA);
//    write_csr(IWDT_KR, 0x5555);
//    write_csr(IWDT_KR, 0xBBBB);
    set_csr(PA, PA2);
    Delay_ms(1);
    set_csr(PA, PA3);
    set_csr(RTC_CR, RTCEN);
    write_csr(RTC_DR, 0x8000);
//    write_csr(PCON, 0x02);
//    asm volatile("WFI");
//    write_csr(IWDT_KR, 0x5555);
//    write_csr(IWDT_KR, 0x2222);
//    write_csr(IWDT_KR, 0x5555);
//    write_csr(IWDT_KR, 0xCCCC);
    set_csr(PA, PA4);
//  write_csr(IWDT_KR, 0x5555);
//  write_csr(IWDT_KR, 0xAAAA);

    while (1)
    {
        IWDT_Regsister_Record = read_csr(IWDT_KR);
        if ((IWDT_Regsister_Record & 0x02))
        {
            set_csr(PA, PIN5);
        }
        else
        {
            clr_csr(PA, PIN5);
        }
    }
}
