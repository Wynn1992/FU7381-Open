/********************************************************************************
 * Copyright (C), 2024, Fortior Technology Co., Ltd.
 *
 * File Name     : ecatcsp.h
 * Author        : Fortiortech Appliction Team
 * Date          : 2024-05-21
 * Description   : EtherCAT CSP Interpolation
 * Version       : 1.0
 * Record        :
 * V1.0          : 2024-05-21
 ********************************************************************************/

#ifndef ECATCSP_H
#define ECATCSP_H

#ifdef  __cplusplus 
extern "C" {
#endif 

/* Includes ------------------------------------------------------------------*/
#include "fu7502.h"


/* Exported_Types ------------------------------------------------------------*/ 

typedef struct
{
    uint16 SYNCPeriodRatio; //同步周期与位置环周期的比值  
    uint16 ExcCnt;
		
    int32 InterpltInputLatch; //上次插补位置，用来求位置变化量--指令单位
    int32 InterpltDltRef;	  //本段位置指令增量--编码器单位
    int32 InterpltIncPer;     //每段累计位置指令增量(放大)  
    int32 InterpltIncPerLatch; //每段上次累计位置指令增量
    int32 InterpltOutput;      //插补结果
    uint8 InitLock;
} EcatCSPTypeDef;


typedef struct {
	int32 InPut;                //输入值
	int32 Remainder;            //计算余数
	uint32 Numerator;
	uint32 Denominator;
} FbPosFactorTypeDef;


/* Exported_Variables --------------------------------------------------------*/
extern EcatCSPTypeDef EcatCSPVar;
extern FbPosFactorTypeDef FbPosFactor;


/* Exported_Functions --------------------------------------------------------*/
extern int32 ECATCSP_PosCmd(void);	//计算插补位置指令
extern void ECATCSP_Init(void);		//参数初始化
extern void ECATCSP_Reset(void);

extern int32 PosUserUnit2EncUnit(FbPosFactorTypeDef * posFactor, int32 posInput);
extern int32 PosEncUnit2UserUnit(FbPosFactorTypeDef * posFactorinverse, int32 posInput);

#ifdef __cplusplus
}
#endif /* extern "C" */ 

#endif

