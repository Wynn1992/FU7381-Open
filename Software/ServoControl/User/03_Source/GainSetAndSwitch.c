/*
 * Copyright (c) 2023-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : GainSetAndSwitch.c
 * Author        : wynn.wang
 * Date          : 2023-08-11
 * Description   : 增益切换
 *
 * Record        :
 * V1.0, 2023-08-11, wynn.wang: Created file
 */


/********************************************************************************
* Header Definition
********************************************************************************/
#include "GainSetAndSwitch.h"


#define SETGNFIR   (1)          // 设置第一增益
#define GNFIRTOSEC (2)          // 第一增益向第二增益切换
#define SETGNSEC   (3)          // 设置第二增益
#define GNSECTOFIR (4)          // 第二增益向第一增益切换
#define GNSEAUTO   (5)          // 增益自调整

#define GNCOEF_Q   (10)


/********************************************************************************
* Macro & Structure Definition
*******************************************************************************/
typedef struct GnSWPIGainTypedef_t
{
	int32 DeltaAccKp;           // 切换时每周期累加的增益（第一增益向第二增益切换）
	int32 DeltaAccKi;           // 切换时每周期累加的增益（第一增益向第二增益切换）

	int32 DeltaDecKp;           // 切换时每周期累加的增益（第二增益向第一增益切换）
	int32 DeltaDecKi;           // 切换时每周期累加的增益（第二增益向第一增益切换）

	int32 DeltaAccVFR;
	int32 DeltaDecVFR;

	int32 GnKpCoef;             // 速度Kp增益切换斜率
	int32 GnKiCoef;             // 速度Ki增益切换斜率

	uint16 GnSWAccTm;			// 速度环增益切换延迟时间（第一增益向第二增益切换）
	uint16 GnSWDecTm;			// 速度环增益切换延迟时间（第二增益向第一增益切换）

	uint16 GnSWDlyTm;           // 增益切换延迟时间

} GnSWPIGainTypedef;

typedef struct
{
	uint16 Vkp1;				 // 速度环比例Kp
	uint16 Vki1;				 // 速度环积分Ki
	uint16 Vkp2;				 // 速度环比例Kp2
	uint16 Vki2;				 // 速度环积分Ki2
	uint16 VkpQSel;				 // 速度环比例Kp的Q值
	uint16 VkiQSel;				 // 速度环积分Ki的Q值

	GnSWPIGainTypedef Vel;
	GnSWPIGainTypedef Pos;

	int32 VFRCoef;

	int32 PosErr;                 // 位置偏差
	int32 PosRef;                 // 位置指令

	int16 IqRef;                  // 转矩指令
	int16 IqSWPointH;             // 转矩指令高切换点
	int16 IqSWPointL;             // 转矩指令低切换点
	int16 VelRef;                 // 速度指令
	int16 VelRefLatch;            // 速度指令锁存值
	int16 ActVel;                 // 实际速度
	int16 DeltaVelRef;            // 速度指令变化率

	int16 VelRefSWPointH;         // 速度指令高切换点
	int16 VelRefSWPointL;         // 速度指令低切换点
	int16 DeltaVelRefSWPointH;    // 速度指令变化率高切换点
	int16 DeltaVelRefSWPointL;    // 速度指令变化率低切换点
	int16 ActVelSWPointH;         // 速度反馈高切换点
	int16 ActVelSWPointL;         // 速度反馈低切换点
	int16 PosErrSWPointH;         // 位置偏差高切换点
	int16 PosErrSWPointL;         // 位置偏差低切换点
	int16 RefDirSWPointH;         // 指令换向高切换点
	int16 RefDirSWPointL;         // 指令换向低切换点

	uint8 RunMod;                // 运行模式
	uint8 RunModLatch;           // 运行模式锁存

	uint8 GnSWMode;               // 增益切换模式
	uint8 GnSWState;              // 增益切换状态

} GnSWPTypedef;



GnSWPTypedef GainSW;

/********************************************************************************
* Internal Routine Prototypes
********************************************************************************/
void GainSW_Init(const GnSWPCfgTypedef* cfg);
void GainSW_realize(const GnSWPCfgTypedef* cfg);
void GainSW_Update(const GnSWPCfgTypedef* cfg);
void GainSW_UpdateIsr(const GnSWPCfgTypedef* cfg);
void GainSwitching_realize(PIControl *p, GNSWCtrlType type);

void GetGnFir(PIControl *p);
void GetGnSec(PIControl *p);
void GetGnFirtoSec(PIControl *p);
void GetGnSectoFir(PIControl *p);
void GetGnSWAuto(PIControl* p, int32 DeltaBase, int32 Kp, int32 ki);
void GetGnLim(PIControl* p);


/**
 * @brief      初始化增益切换
 * @param[in]  cfg    配置参数
 */
void GainSW_Init(const GnSWPCfgTypedef* cfg)
{
    GainSW_Update(cfg);
}


/**
 * @brief      增益切换相关变量更新
 * @param[in]  cfg    配置参数
 */
void GainSW_Update(const GnSWPCfgTypedef * cfg)
{
    int32 DeltaVel = 0;
	int32 GnSwLvl = 0;
    int32 GnSwHysteresis = 0;
    int32 PKP_Diff = 0;
    int32 PKI_Diff = 0;
    int32 VKP_Diff = 0;
    int32 VKI_Diff = 0;
    int32 VFR_Diff = 0;
	int32 TempH = 0;
	int32 TempL = 0;

	if ((*cfg->pVp) == 0 || (*cfg->pVp2) == 0 ||
		((*cfg->pVp) & 0xC000) == ((*cfg->pVp2) & 0xC000))
	{
		GainSW.Vkp1 = (*cfg->pVp) & 0x3FFF;
		GainSW.Vkp2 = (*cfg->pVp2)& 0x3FFF;
		GainSW.VkpQSel = (*cfg->pVp)& 0xC000;
	}

	if ((*cfg->pVi) == 0 || (*cfg->pVi2) == 0 ||
		((*cfg->pVi) & 0xC000) == ((*cfg->pVi2) & 0xC000))
	{
		GainSW.Vki1 = (*cfg->pVi) & 0x3FFF;
		GainSW.Vki2 = (*cfg->pVi2) & 0x3FFF;
		GainSW.VkiQSel = (*cfg->pVi) & 0xC000;
	}
	
	GainSW.GnSWMode = *cfg->pGnSWMode;
	if (GainSW.GnSWMode == 0) return;
	
	GainSW.Pos.GnSWDlyTm = (*cfg->pGnSWDlyTm) * (int32)cfg->PosCtrlFreq / 10; 
	GainSW.Vel.GnSWDlyTm = (*cfg->pGnSWDlyTm) * (int32)cfg->VelCtrlFreq / 10;
	
	GainSW.Pos.GnSWAccTm = (*cfg->pGnSWPAccTm) * (int32)cfg->PosCtrlFreq / 10;
	if(GainSW.Pos.GnSWAccTm <= 0) GainSW.Pos.GnSWAccTm = 1;
	GainSW.Pos.GnSWDecTm = (*cfg->pGnSWPDecTm) * (int32)cfg->PosCtrlFreq / 10;
	if(GainSW.Pos.GnSWDecTm <= 0) GainSW.Pos.GnSWDecTm = 1;
	GainSW.Vel.GnSWAccTm = (*cfg->pGnSWVAccTm) * (int32)cfg->VelCtrlFreq / 10;
	if(GainSW.Vel.GnSWAccTm <= 0) GainSW.Vel.GnSWAccTm = 1;
	GainSW.Vel.GnSWDecTm = (*cfg->pGnSWVDecTm) * (int32)cfg->VelCtrlFreq / 10;
	if(GainSW.Vel.GnSWDecTm <= 0) GainSW.Vel.GnSWDecTm = 1;

    //增益切换等级与时滞，等级＜迟滞的情况时，在内部重新设定为迟滞＝等级
	GnSwLvl = *cfg->pGnSwLvl;
    GnSwHysteresis = *cfg->pGnSwHysteresis;
    if(GnSwLvl < GnSwHysteresis)  GnSwHysteresis = GnSwLvl;

    //获取增益切换时转矩指令切换点 (输入值与RMSCURRENT同百分比，0.1%)   
    TempH = (int32)(GnSwLvl + GnSwHysteresis) * (*cfg->pRmsCurrent) / 1000;
	TempL = (int32)(GnSwLvl - GnSwHysteresis) * (*cfg->pRmsCurrent) / 1000;
	GainSW.IqSWPointH = (int16)TempH;
	GainSW.IqSWPointL = (int16)TempL;

    //获取增益切换时速度指令切换点 (输入值与MOTORMAXSPEED同单位，0.1rpm)
    TempH = (int32)(GnSwLvl + GnSwHysteresis) * 16384 / (*cfg->pMaxSpeed) / 10;
	TempL = (int32)(GnSwLvl - GnSwHysteresis) * 16384 / (*cfg->pMaxSpeed) / 10;
	GainSW.VelRefSWPointH = (int16)TempH;
	GainSW.VelRefSWPointL = (int16)TempL;

	//获取增益切换时速度指令变化率切换点 (输入值是1s内速度的变化率，与MOTORMAXSPEED同单位，0.1rpm/s)	
	GainSW.DeltaVelRefSWPointH = (int16)TempH;
	GainSW.DeltaVelRefSWPointL = (int16)TempL;

    //获取增益切换时实际速度切换点 (输入值与MOTORMAXSPEED同单位，0.1rpm)
	GainSW.ActVelSWPointH = (int16)TempH;
	GainSW.ActVelSWPointL = (int16)TempL;

	//获取增益切换时位置偏差切换点
	GainSW.PosErrSWPointH = (int16)(GnSwLvl + GnSwHysteresis);
	GainSW.PosErrSWPointL = (int16)(GnSwLvl - GnSwHysteresis);

	//获取增益切换时指令换向切换点
	GainSW.RunMod = *cfg->pRunMod;
    if(GainSW.RunMod == POSMOD)
    {
        TempH = (int32)(0 + GnSwHysteresis);
	    TempL = (int32)(0 - GnSwHysteresis);	
	}
	else if(GainSW.RunMod == VELMOD)
	{
	    TempH = (int32)(0 + GnSwHysteresis) * 16384 / (*cfg->pMaxSpeed) / 10;
	    TempL = (int32)(0 - GnSwHysteresis) * 16384 / (*cfg->pMaxSpeed) / 10;	
	}
	else if(GainSW.RunMod == CURMOD)
	{
	    TempH = (int32)(0 + GnSwHysteresis) * (*cfg->pRmsCurrent) / 1000;
	    TempL = (int32)(0 - GnSwHysteresis) * (*cfg->pRmsCurrent) / 1000; 
	}
	else
	{
	    TempH = (int32)(0 + GnSwHysteresis);
	    TempL = (int32)(0 - GnSwHysteresis);	
	}
	
	GainSW.RefDirSWPointH = (int16)TempH;
	GainSW.RefDirSWPointL = (int16)TempL;

	//获取增益切换的斜率系数 (单位0.1rpm)
	DeltaVel = 2 * (GnSwHysteresis << 14) /(*cfg->pMaxSpeed) / 10;
	if(DeltaVel <= 0) DeltaVel = 1;

	PKP_Diff = ((int32)(*cfg->pPp2) -(int32)(*cfg->pPp)) << GNCOEF_Q;
	PKI_Diff = ((int32)(*cfg->pPi2) - (int32)(*cfg->pPi)) << GNCOEF_Q;
	VKP_Diff = ((int32) GainSW.Vkp2 - (int32) GainSW.Vkp1) << GNCOEF_Q;
	VKI_Diff = ((int32) GainSW.Vki2 - (int32) GainSW.Vki1) << GNCOEF_Q;
	VFR_Diff = ((int32)(*cfg->pVfr2) - (int32)(*cfg->pVfr));
	
    GainSW.Pos.GnKpCoef = PKP_Diff / DeltaVel;
	GainSW.Pos.GnKiCoef = PKI_Diff / DeltaVel;
	GainSW.Vel.GnKpCoef = VKP_Diff / DeltaVel;
	GainSW.Pos.GnKiCoef = VKI_Diff / DeltaVel;
	GainSW.VFRCoef = VFR_Diff / DeltaVel;

	GainSW.Pos.DeltaAccKp = PKP_Diff / GainSW.Pos.GnSWAccTm;
	GainSW.Pos.DeltaAccKi = PKI_Diff / GainSW.Pos.GnSWAccTm;
	GainSW.Vel.DeltaAccKp = VKP_Diff / GainSW.Vel.GnSWAccTm;
	GainSW.Vel.DeltaAccKi = VKI_Diff / GainSW.Vel.GnSWAccTm;
	GainSW.Vel.DeltaAccVFR = VFR_Diff / GainSW.Vel.GnSWAccTm;

	GainSW.Pos.DeltaDecKp = -PKP_Diff / GainSW.Pos.GnSWDecTm;
	GainSW.Pos.DeltaDecKi = -PKI_Diff / GainSW.Pos.GnSWDecTm;
	GainSW.Vel.DeltaDecKp = -VKP_Diff / GainSW.Vel.GnSWDecTm;
	GainSW.Vel.DeltaDecKi = -VKI_Diff / GainSW.Vel.GnSWDecTm;
	GainSW.Vel.DeltaDecVFR = -VFR_Diff / GainSW.Vel.GnSWDecTm;
	
}

/**
 * @brief      增益切换相关变量实时更新，中断函数调用，计算1ms的速度指令变化率
 * @param[in]  cfg    配置参数
 */
void GainSW_UpdateIsr(const GnSWPCfgTypedef* cfg)
{
    static uint16 DeltaVelRefCnt = 0;
	
	GainSW.IqRef = *cfg->pIqRef;
	GainSW.VelRef = *cfg->pVelRef;
	GainSW.ActVel = *cfg->pActVel;
	GainSW.PosErr = *cfg->pPosErr;
	GainSW.PosRef = *cfg->pPosRef;

    if(DeltaVelRefCnt > cfg->PosCtrlFreq)
    {
		GainSW.DeltaVelRef = GainSW.VelRef - GainSW.VelRefLatch;
	    GainSW.VelRefLatch = GainSW.VelRef;

		DeltaVelRefCnt = 0;
	}
	else
	{
        DeltaVelRefCnt++;
	}
	
}

/**
 * @brief      更新电流、速度等实时变量以及增益切换状态
 * @param[in]  cfg    配置参数
 */
void GainSW_realize(const GnSWPCfgTypedef* cfg)
{	
	GainSW_UpdateIsr(cfg);

    switch(GainSW.GnSWMode)
    {
        // 第一增益固定
        case 0:

		    GainSW.GnSWState = SETGNFIR;
			
			break;

		// 手动切换
        case 1:
        	if (cfg->GnSwitch)
        	{
        		GainSW.GnSWState = GNFIRTOSEC;
        	}
        	else
        	{
        		GainSW.GnSWState = GNSECTOFIR;
        	}
		    break;

        // 转矩指令大
		case 2:

		    if(ABS(GainSW.IqRef) > ABS(GainSW.IqSWPointH))
		    {
                GainSW.GnSWState = GNFIRTOSEC;
			}
			else if(ABS(GainSW.IqRef) <= ABS(GainSW.IqSWPointL))
			{
                GainSW.GnSWState = GNSECTOFIR;
			}
			
		    break;

        // 速度指令大
		case 3:
			
		    if(ABS(GainSW.VelRef) > ABS(GainSW.VelRefSWPointH))
		    {
                GainSW.GnSWState = GNFIRTOSEC;
			}
			else if(ABS(GainSW.VelRef) <= ABS(GainSW.VelRefSWPointL))
			{
                GainSW.GnSWState = GNSECTOFIR;
			}

		    break;

        // 速度指令变化率大
		case 4:
 
		    if(GainSW.RunMod != VELMOD)
		    {
                 GainSW.GnSWState = SETGNFIR;
			}
			else
			{
                if(ABS(GainSW.DeltaVelRef) >= ABS(GainSW.DeltaVelRefSWPointH))
                {
                    GainSW.GnSWState = GNFIRTOSEC;
				}
				else if(ABS(GainSW.DeltaVelRef) <= ABS(GainSW.DeltaVelRefSWPointL))
				{
                    GainSW.GnSWState = GNSECTOFIR;
				}
			}

		    break;

        // 实际速度大
		case 5:

		    if(GainSW.RunMod > CURMOD)
		    {
		        if(ABS(GainSW.ActVel) >= ABS(GainSW.ActVelSWPointH))
		        {
                    GainSW.GnSWState = GNFIRTOSEC;
				}
				else if(ABS(GainSW.ActVel) <= ABS(GainSW.ActVelSWPointL))
				{
                    GainSW.GnSWState = GNSECTOFIR;
				}
			}

		    break;

        // 位置偏差大
		case 6:
			
		    if(GainSW.RunMod != POSMOD)
		    {
                GainSW.GnSWState = SETGNFIR;
			}
			else
			{
                if(ABS(GainSW.PosErr) >= ABS(GainSW.PosErrSWPointH))
                {
                    GainSW.GnSWState = GNFIRTOSEC;
				}
				else if(ABS(GainSW.PosErr) <= ABS(GainSW.PosErrSWPointL))
				{
                    GainSW.GnSWState = GNSECTOFIR;
				}
			}
			
			break;

        // 速度指令成比例切换
        case 7:

		    if(ABS(GainSW.VelRef) <= GainSW.VelRefSWPointL)
		    {
                 GainSW.GnSWState = SETGNFIR;
			}
			else if(ABS(GainSW.VelRef) >= GainSW.VelRefSWPointH)
			{
                 GainSW.GnSWState = SETGNSEC;
			}
			else
			{
                 GainSW.GnSWState = GNSEAUTO;
			}

		    break;

        // 有位置指令
		case 8:

            if(GainSW.RunMod != POSMOD)
            {
                GainSW.GnSWState = SETGNFIR;
			}
			else
			{
	            if(ABS(GainSW.PosRef) != 0)
	            {
                    GainSW.GnSWState = GNFIRTOSEC;
				}
				else
				{
                    GainSW.GnSWState = GNSECTOFIR;
				}
			}
		
		    break;

        // 定位完成有效
		case 9:
			
			if(GainSW.RunMod != POSMOD)
			{
                GainSW.GnSWState = SETGNFIR;
			}
			else
			{
                if(cfg->InPos)
                {
                    GainSW.GnSWState = GNFIRTOSEC;
				}
				else
				{
                    GainSW.GnSWState = GNSECTOFIR;
				}				
			}

		    break;

		// 有位置指令+实际速度
		case 10:

           	if(GainSW.RunMod != POSMOD)
			{
                GainSW.GnSWState = SETGNFIR;
			}
			else
			{
                if(ABS(GainSW.PosRef) != 0)
                {
                    GainSW.GnSWState = GNFIRTOSEC;
				}
				else
				{
                    if(ABS(GainSW.ActVel) <= ABS(GainSW.ActVelSWPointL))
                    {
                         GainSW.GnSWState = GNSECTOFIR;
					}					
				}				
			}

		    break;

        // 指令方向改变
		case 11:

		    if(GainSW.RunMod == POSMOD)
		    {
                if(GainSW.RunModLatch != GainSW.RunMod)
                {
                    GainSW.GnSWState = SETGNFIR;
				}
				else
				{
                    if(GainSW.PosRef > GainSW.RefDirSWPointH)
                    {
                        if((GainSW.GnSWState == SETGNSEC) || (GainSW.GnSWState == GNFIRTOSEC) || (GainSW.GnSWState == GNSECTOFIR))
                        {
                            GainSW.GnSWState = GNSECTOFIR;
						}
						else
						{
                            GainSW.GnSWState = SETGNFIR;
						}
					}
					else if(GainSW.PosRef < GainSW.RefDirSWPointL)
					{
                        if((GainSW.GnSWState == SETGNFIR) || (GainSW.GnSWState == GNSECTOFIR) || (GainSW.GnSWState == GNFIRTOSEC))
                        {
                            GainSW.GnSWState = GNFIRTOSEC;
						}
						else
						{
                            GainSW.GnSWState = SETGNSEC;
						}
					}
				}
			}
			else if(GainSW.RunMod == VELMOD)
			{
                if(GainSW.RunModLatch != GainSW.RunMod)
                {
                    GainSW.GnSWState = SETGNFIR;
				}
				else
				{
                    if(GainSW.VelRef > GainSW.RefDirSWPointH)
                    {
                        if((GainSW.GnSWState == SETGNSEC) || (GainSW.GnSWState == GNFIRTOSEC) || (GainSW.GnSWState == GNSECTOFIR))
                        {
                            GainSW.GnSWState = GNSECTOFIR;
						}
						else
						{
                            GainSW.GnSWState = SETGNFIR;
						}
					}
					else if(GainSW.VelRef < GainSW.RefDirSWPointL)
					{
                        if((GainSW.GnSWState == SETGNFIR) || (GainSW.GnSWState == GNSECTOFIR) || (GainSW.GnSWState == GNFIRTOSEC))
                        {
                            GainSW.GnSWState = GNFIRTOSEC;
						}
						else
						{
                            GainSW.GnSWState = SETGNSEC;
						}
					}
				}
			}
			else
			{
                GainSW.GnSWState = SETGNFIR;
			}

		    break;

		default:

		    GainSW.GnSWState = SETGNFIR;

		    break;
				
	}

	GainSW.RunModLatch = GainSW.RunMod;

}


/**
 * @brief      执行增益切换，更新PI增益
 * @param[in]  p    指向PIControl实例的指针
 * @param[in]  type    0: 位置环  1: 速度环
 */
void GainSwitching_realize(PIControl *p, GNSWCtrlType type)
{
	int32 DeltaBase = 0;
	int32 kp = 0;
	int32 ki = 0;

	if(p->GnSWStateLatch != GainSW.GnSWState)
	{
       p->GnSWState = GainSW.GnSWState;	   
	}
	
	if (p->GnSWState != GNSEAUTO)
	{
		p->AutoFlag = 0;
	}

	switch(p->GnSWState)
	{
        case SETGNFIR:

        	GetGnFir(p);

        	break;

		case GNFIRTOSEC:
			
			GetGnFirtoSec(p);

		    break;

		case SETGNSEC:

		    GetGnSec(p);

		    break;

		case GNSECTOFIR:

		    GetGnSectoFir(p);
            
		    break;

		case GNSEAUTO:
		    
			if(GainSW.GnSWMode == 7)
            {                
                
            	if (p->GnSWStateLatch == SETGNFIR)
            	{
            		p->AutoFlag = UPFLAG;
            	}
            	else if (p->GnSWStateLatch == SETGNSEC)
            	{
            		p->AutoFlag = DOWNFLAG;
            	}          	
            	
            	if (p->AutoFlag == UPFLAG)
                {
                	kp = p->Kp1;
                	ki = p->Ki1;
                	DeltaBase = ABS(ABS(GainSW.VelRef) - GainSW.VelRefSWPointL);
                	switch (type)
                	{
                	case GNSWCTRL_POS:
                		p->pGnSW->GnKpCoef = GainSW.Pos.GnKpCoef;
                		p->pGnSW->GnKiCoef = GainSW.Pos.GnKiCoef;
                		break;
                	case GNSWCTRL_SPD:
                		p->pGnSW->GnKpCoef = GainSW.Vel.GnKpCoef;
                		p->pGnSW->GnKiCoef = GainSW.Vel.GnKiCoef;
                		break;
                	default:
                		break;
                	}    	
                	GetGnSWAuto(p, DeltaBase, kp, ki);
                	
                }
                else if (p->AutoFlag == DOWNFLAG)
                {
                	kp = p->Kp2;
                	ki = p->Ki2;
                	DeltaBase = ABS(GainSW.VelRefSWPointH - ABS(GainSW.VelRef));
                	switch (type)
                	{
                	case GNSWCTRL_POS:
                		p->pGnSW->GnKpCoef = 0 - GainSW.Pos.GnKpCoef;
                		p->pGnSW->GnKiCoef = 0 - GainSW.Pos.GnKiCoef;
                		break;
                	case GNSWCTRL_SPD:
                		p->pGnSW->GnKpCoef = 0 - GainSW.Vel.GnKpCoef;
                		p->pGnSW->GnKiCoef = 0 - GainSW.Vel.GnKiCoef;
                		break;
                	default:
                		break;
                	}
                	
                	GetGnSWAuto(p, DeltaBase, kp, ki);
                	
                }
		    }


		    break;

		default:
			
		    GetGnFir(p);
			
		    break;
	}
	
	GetGnLim(p);
	
	p->GnSWStateLatch = GainSW.GnSWState;
	
}


/**
 * @brief      应用第一组增益
 * @param[in]  p    指向PIControl实例的指针
 */
void GetGnFir(PIControl* p)
{
	p->Kp = p->Kp1;
	p->Ki = p->Ki1;
	p->Kf = (uint32)p->Kp * (uint32)p->Kvf1;
	p->Kf = p->Kf >> 16;

	p->GnSWTmAccCnt = 0;
	p->GnSWTmDecCnt = 0;
	p->GnSWDlyTmCnt = 0;
}


/**
 * @brief      应用第二组增益
 * @param[in]  p    指向PIControl实例的指针
 */
void GetGnSec(PIControl *p)
{
    p->Kp = p->Kp2;
	p->Ki = p->Ki2;
	p->Kf = (uint32)p->Kp * (uint32)p->Kvf2;
	p->Kf = p->Kf >> 16;
	
	p->GnSWTmAccCnt = 0;
	p->GnSWTmDecCnt = 0;
	p->GnSWDlyTmCnt = 0;
	
}

/**
 * @brief      从第一组增益切换到第二组增益
 * @param[in]  p    指向PIControl实例的指针
 */
void GetGnFirtoSec(PIControl *p)
{
	if (p->GnSWTmAccCnt < p->pGnSW->GnSWAccTm)
	{
		p->GnSWTmAccCnt++;
		p->Kp = (((int32)p->Kp1 << GNCOEF_Q) + (int32)p->GnSWTmAccCnt * p->pGnSW->DeltaAccKp) >> GNCOEF_Q;
		p->Ki = (((int32)p->Ki1 << GNCOEF_Q) + (int32)p->GnSWTmAccCnt * p->pGnSW->DeltaAccKi) >> GNCOEF_Q;
		p->Kvf = p->Kvf1 + p->GnSWTmAccCnt * p->pGnSW->DeltaAccVFR;
	}
	else
	{
        p->Kp = p->Kp2;
		p->Ki = p->Ki2;
		p->Kvf = p->Kvf2;
		p->GnSWTmAccCnt = p->pGnSW->GnSWAccTm;
		p->GnSWState = SETGNSEC;		
	}
	
	p->Kf = (uint32)p->Kp * (uint32)p->Kvf;
	p->Kf = p->Kf >> 16;
	
	p->GnSWTmDecCnt = 0;
	p->GnSWDlyTmCnt = 0;

}

/**
 * @brief      从第二组增益切换到第一组增益
 * @param[in]  p    指向PIControl实例的指针
 */
void GetGnSectoFir(PIControl *p)
{
    if(p->GnSWDlyTmCnt < p->pGnSW->GnSWDlyTm)
    {
        p->GnSWDlyTmCnt++;
        p->GnSWTmDecCnt = 0;
		p->Kp = p->Kp2;
		p->Ki = p->Ki2;	
		p->Kvf = p->Kvf2;
	}
	else
	{
        p->GnSWDlyTmCnt = p->pGnSW->GnSWDlyTm;

		if(p->GnSWTmDecCnt < p->pGnSW->GnSWDecTm)
		{
			p->GnSWTmDecCnt++;
            p->Kp = (((int32)p->Kp2 << GNCOEF_Q) + (int32)p->GnSWTmDecCnt * p->pGnSW->DeltaDecKp) >> GNCOEF_Q;
            p->Ki = (((int32)p->Ki2 << GNCOEF_Q) + (int32)p->GnSWTmDecCnt * p->pGnSW->DeltaDecKi) >> GNCOEF_Q;
            p->Kvf = p->Kvf2 + p->GnSWTmDecCnt * p->pGnSW->DeltaDecVFR;
		}
		else
		{
            p->Kp = p->Kp1;
    		p->Ki = p->Ki1;   
    		p->Kvf = p->Kvf1;
    		p->GnSWTmDecCnt = p->pGnSW->GnSWDecTm;
			p->GnSWState = SETGNFIR;
		}
	}
	
	p->Kf = (uint32)p->Kp * (uint32)p->Kvf;
	p->Kf = p->Kf >> 16;
	
	p->GnSWTmAccCnt = 0;
}


/**
 * @brief      增益自调整
 * @param[in]  p    指向PIControl实例的指针
 */
void GetGnSWAuto(PIControl *p,int32 DeltaBase, int32 Kp, int32 ki)
{

    p->Kp = Kp + ((p->pGnSW->GnKpCoef * DeltaBase) >> GNCOEF_Q);
	p->Ki = ki + ((p->pGnSW->GnKiCoef * DeltaBase) >> GNCOEF_Q);
	p->Kf = (uint32)p->Kp * (uint32)p->Kvf;
	p->Kf = p->Kf >> 16;
	
	p->GnSWTmAccCnt = 0;
	p->GnSWTmDecCnt = 0;
	p->GnSWDlyTmCnt = 0;

}

/**
 * @brief      限制当前增益在两组增益之间
 * @param[in]  p    指向PIControl实例的指针
 */
void GetGnLim(PIControl* p)
{
	int32 KpMax, KiMax = 0;
	int32 KpMin, KiMin = 0;
	
    KpMax = MAX(p->Kp1, p->Kp2);
	KpMin = MIN(p->Kp1, p->Kp2);
	KiMax = MAX(p->Ki1, p->Ki2);
	KiMin = MIN(p->Ki1, p->Ki2);
	
	p->Kp = MIN(KpMax, p->Kp);
	p->Kp = MAX(KpMin, p->Kp);
	p->Ki = MIN(KiMax, p->Ki);
	p->Ki = MAX(KiMin, p->Ki);
}


/**
 * @brief      获取指向增益切换中速度环变量的指针
 * @return     指向已配置完成的 GnSWPIGainTypedef 实例的指针
 */
GnSWPIGainTypedef* GainSW_GetSWVelParam(void)
{
	return &GainSW.Vel;
}


/**
 * @brief      获取指向增益切换中位置环变量的指针
 * @return     指向已配置完成的 GnSWPIGainTypedef 实例的指针
 */
GnSWPIGainTypedef* GainSW_GetSWPosParam(void)
{
	return &GainSW.Pos;
}
/********************************* END OF FILE *********************************/

