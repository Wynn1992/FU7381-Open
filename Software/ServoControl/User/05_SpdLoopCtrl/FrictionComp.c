/*
 * Copyright (c) 2024-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : FrictionComp.c
 * Author        : wynn.wang
 * Date          : 2024-08-01
 * Description   : 重力/摩擦力补偿
 *
 * Record        :
 * V1.0, 2024-08-01, wynn.wang: Created file
 */


/********************************************************************************
 * Header Definition
 ********************************************************************************/
#include "FrictionComp.h"


/********************************************************************************
 * Macro & Structure Definition
 *******************************************************************************/
#define FRICMP_MODE_OFF				( 0 )
#define FRICMP_MODE_ONE				( 1 )

#define PTPCMD						( 0 )
#define VELCMD						( 1 )
#define VELFDB						( 2 )



/* ------ FrictionComp Type ------ */
typedef struct
{
	FriCmpCfgTypedef* pCfg;
	int16 FricCmpIq;
	int16 VelFdb;

	LowPassFiltTypedef* Filter;
	uint8 FilterMem[LPFILT_MEM_SIZE];

} FriCmpTypedef;



FriCmpTypedef FriComp;

/********************************************************************************
 * Internal Routine Prototypes
 ********************************************************************************/
void FricCmp_Init(FriCmpCfgTypedef* cfg);
int16 GraCmp_realize(void);
int16 FricCmp_realize(void);
int16 FricCmp_Clr(void);

/**
 * @brief      初始化摩擦力补偿
 * @param[in]  cfg    配置参数
 */
void FricCmp_Init(FriCmpCfgTypedef* cfg)
{
	memset(&FriComp, 0, sizeof(FriCmpTypedef));
	FriComp.pCfg = cfg;

	FriComp.Filter = LowPassFilt_Init(FriComp.FilterMem, (int32) FriComp.pCfg->FricLpfHz, 
		(int32) FriComp.pCfg->CurFileFreq * 10);
}


/**
 * @brief      计算重力补偿电流
 * @return     重力补偿电流
 */
int16 GraCmp_realize(void)
{
	int16 GraCmpIq = 0;

//	temp = usSRegHoldBuf[IGRAV];
//
//	if ((mcFocCtrl.RunMod >= VELMOD) && (temp != 0))
//	{
//
//		if (temp > usSRegHoldBuf[RMSCURRENT])
//			temp = usSRegHoldBuf[RMSCURRENT];
//
///*		if (mcFocCtrl.EAngDir)
//		{
//			GraCmpIq = -(int16)temp;
//		}
//		else
//		{
//			GraCmpIq = (int16)temp;
//		}*/
//
//	}
//	else
	{
		GraCmpIq = 0;
	}

	return GraCmpIq;
}


/**
 * @brief      计算摩擦力补偿电流
 * @return     摩擦力补偿电流
 */
int16 FricCmp_realize(void)
{
	int16 FricCmpIq = 0;

	if ((FriComp.pCfg->FricMod == FRICMP_MODE_OFF)
		|| ((FriComp.pCfg->PosCmpIq == 0) && (FriComp.pCfg->NegCmpIq == 0)))
	{
		LowPassFilt_Clr(FriComp.Filter);
		return 0;
	}
	else if (FriComp.pCfg->FricMod == FRICMP_MODE_ONE)
	{
		if (FriComp.pCfg->FricVSrc == PTPCMD)
		{
			FriComp.VelFdb = *FriComp.pCfg->pTargetReftoSpd;
		}
		else if (FriComp.pCfg->FricVSrc == VELCMD)
		{
			FriComp.VelFdb = *FriComp.pCfg->pCmdVel;
		}
		else if (FriComp.pCfg->FricVSrc == VELFDB)
		{
			FriComp.VelFdb = *FriComp.pCfg->pActVel;
		}
		else
		{
			FriComp.VelFdb = *FriComp.pCfg->pTargetReftoSpd;
		}

		if (*FriComp.pCfg->pRunMod >= POSMOD)
		{
			if ((FriComp.VelFdb > FriComp.pCfg->PosVelValue) && (FriComp.pCfg->PosVelValue < FriComp.pCfg->MaxSpeed))
			{
				FriComp.FricCmpIq = 0;
			}
			else if (FriComp.VelFdb > FriComp.pCfg->PosVelDeadBand)
			{
				FriComp.FricCmpIq = FriComp.pCfg->PosCmpIq;
			}
			else
			{

			}

			if ((FriComp.VelFdb < FriComp.pCfg->NegVelValue) && (FriComp.pCfg->NegVelValue > (-FriComp.pCfg->MaxSpeed)))
			{
				FriComp.FricCmpIq = 0;
			}
			else if (FriComp.VelFdb < FriComp.pCfg->NegVelDeadBand)
			{
				FriComp.FricCmpIq = FriComp.pCfg->NegCmpIq;
			}
			else
			{

			}

		}
		else
		{
			FriComp.FricCmpIq = 0;
		}

	}
	else
	{
		FriComp.FricCmpIq = 0;
	}

	FricCmpIq = (int16)FriComp.FricCmpIq;

	if (FriComp.pCfg->FricLpfHz < 20000)
	{
		FricCmpIq = (int16)LowPassFilt_realize(FriComp.Filter, FricCmpIq);
	}

/*	if (mcFocCtrl.EAngDir)
	{
		FricCmpIq = -(int16)FricCmpIq;
	}
	else
	{
		FricCmpIq = (int16)FricCmpIq;
	}*/

	return FricCmpIq;
}


/**
 * @brief      复位摩擦力补偿
 */
int16 FricCmp_Clr(void)
{
	memset(&FriComp, 0, sizeof(FriCmpTypedef));
	LowPassFilt_Clr(FriComp.Filter);
	return 0;
}


/********************************* END OF FILE *********************************/