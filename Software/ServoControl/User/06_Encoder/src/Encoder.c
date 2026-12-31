/*
 * Copyright (c) 2022-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : Encoder.c
 * Author        : Victor Jin
 * Date          : 2022-09-21
 * Description   : Encoder decoding function.
 *
 * Record        :
 * V1.0, 2022-09-21, Victor Jin: Created file
 */


#include <Myproject.h>
#include <Encoder.h>

Encoder_TypeDef mcEncoder;

#if (HARDWARE_VERSION == HARDWARE_LOWVOL_SERVO_SWITCH)
/* TESTVAR2: 0x73, mode, then a bitmap of unexpected startup readbacks.
 * Bit 7 = HALL_RT request, bit 6 = bench-only build. Bits 5..0 report errors.
 * The 0xFF2/0xFE5 registers are shared with factory trim. Only touch named bits.
 */
static uint16 Rdc_StartupStatus(void)
{
    uint16 status = 0x7300U | (SERVO_RDC_HALL_RT << 7) | (SERVO_RDC_BENCH_ONLY << 6);
    if (!(read_csr(CK_CR) & RDC_CKEN)) status |= 0x01U;
    if (read_csr(RDC_BCFG18) & RDC_MODE_CLEAR) status |= 0x02U;
    if ((read_csr(RDC_BCFG5) & (RDC_BIAS_SET | RDC_BIAS_CLEAR)) != RDC_BIAS_SET) status |= 0x04U;
    if ((read_csr(RDC_AMR_CR) & (RDC_AMR_AFE_PD | RDC_AMR_PGAGS_MASK | RDC_AMR_ADC_PD_MASK | 0x0FU)) != RDC_AMR_ON) status |= 0x08U;
    if ((read_csr(RDC_HALL_CR) & (RDC_HALL_ADC_PD_MASK | RDC_HALL_ON)) != RDC_HALL_ON) status |= 0x10U;
    if ((read_csr(VREF_VHALF_CR) & VREFEN) == 0 || (read_csr(RDC_CHP_CR) & RDC_CHP_CR_CP_RUN) == 0) status |= 0x20U;
    return status;
}

static void Rdc_Encoder_Init(void)
{
    set_csr(CK_CR, RDC_CKEN);
    set_csr(RDC_CHP_CR, RDC_CHP_CR_CP_RUN);

    /* Normal angle decoding. No write-one reset, no CIC test or handshake. */
    write_csr(CFG_KEY, 0x90);
    write_csr(CFG_KEY, 0x62);
    clr_csr(RDC_BCFG18, RDC_MODE_CLEAR);
    set_csr(RDC_BCFG5, RDC_BIAS_SET);
    clr_csr(RDC_BCFG5, RDC_BIAS_CLEAR);
    write_csr(CFG_KEY, 0x21);

    clr_csr(RDC_AMR_CR, RDC_AMR_AFE_PD | RDC_AMR_ADC_PD_MASK | RDC_AMR_PGAGS_MASK);
    set_csr(RDC_AMR_CR, RDC_AMR_ON);
    clr_csr(RDC_HALL_CR, RDC_HALL_ADC_PD_MASK);
    set_csr(RDC_HALL_CR, RDC_HALL_ON);
    set_csr(RDC_CR1, RDC_CR1_DSM_NSD_SEL);
    clr_csr(RDC_CR0, RDC_HALL_PGAGS_MASK | RDC_CAL_SEL | RDC_LEV_SEL1 | RDC_LEV_SEL0
        | RDC_OSR_SEL1 | RDC_OSR_SEL0 | RDC_HALL_RT_EN | RDC_CALI_DIS);
    set_csr(RDC_CR0, RDC_KPER_SEL1 | RDC_KPER_SEL0 | RDC_HALL_CLKSPINS_SEL
        | RDC_OSR_SEL2 | RDC_DIAG_EN | (SERVO_RDC_HALL_RT * RDC_HALL_RT_EN)
        | (SERVO_RDC_CALI_DIS * RDC_CALI_DIS));
    Delay_ms(2);
    usSRegInBuf[TESTVAR2] = Rdc_StartupStatus();
}

/* Unsigned single-turn sample. Mechanical accuracy depends on magnet geometry. */
static uint32 Rdc_Encoder_GetPos(void)
{
    return (uint32)read_csr(RDC_THE) >> 16;
}
#endif


/**
 * @brief      编码器初始化函数
 */
void Encoder_Init(void)
{
	memset(&mcEncoder, 0, sizeof(Encoder_TypeDef));

#if (ENCODER_SEL_ABZ_ENABLED > 0 || FUNC_PROBE_ENABLED > 0 || FUNC_PCOM_ENABLED > 0) && (HARDWARE_VERSION != HARDWARE_LOWVOL_SERVO_SWITCH)
	Timer2_Init(); // QEP增量编码器 ABZ+绝对值+霍尔（主）
	Timer5_Init(); // QEP增量编码器 ABZ+霍尔（副）
#endif

#if (HARDWARE_VERSION == HARDWARE_LOWVOL_SERVO_SWITCH)
	Rdc_Encoder_Init(); // 片内磁编码器
#endif

#if ENCODER_SEL_HALL_ENABLED > 0
	HallPinInit();
#endif

#if ENCODER_SEL_TMG_ENABLED > 0
	TMG_Encoder_Init();
#endif

#if ENCODER_SEL_BISS_ENABLED > 0
	BiSS_Encoder_Init();
#endif
	
#if ENCODER_SEL_SPI_ENABLED > 0
	SPI_Encoder_Init();
#endif
	
#if ENCODER_SEL_SPI2_ENABLED > 0
	SPI2_Encoder_Init();
#endif

#if ENCODER_SEL_PWM_ENABLED > 0
	PWM_Encoder_Init();
#endif
	
#ifdef SLRE_PIN
	set_csr(SLRE_OE, SLRE_PIN);
	clr_csr(SLRE_PU, SLRE_PIN);							// 关闭上拉
#endif
#ifdef MARE_PIN
	set_csr(MARE_OE, MARE_PIN);
	clr_csr(MARE_PU, MARE_PIN);							// 关闭上拉
#endif
	
	// 根据当前编码器类型做使能
	Encoder_Switch();
}


/**
 * @brief      编码器使能函数，根据不同编码器类型自动选择使能去使能
 */
void Encoder_Switch(void)
{
#if (ENCODER_SEL_ABZ_ENABLED > 0) && (HARDWARE_VERSION != HARDWARE_LOWVOL_SERVO_SWITCH)
	if (mcEncoder.TypeSelect == ENCODER_SEL_ABZ ||
		mcEncoder.TypeSelect == ENCODER_SEL_ABZ_HALL) // QEP增量编码器
	{
		Timer2_Enable();
#ifdef SLRE_PIN
		clr_csr(SLRE_GPIO, SLRE_PIN);							// 拉低SL的RE脚
#endif
#ifdef MARE_PIN
		clr_csr(MARE_GPIO, MARE_PIN);							// 拉低MA的RE脚
#endif
		
		if (mcEncoder.LoadTypeSelect != ENCODER2_SEL_ABZ &&
			mcEncoder.LoadTypeSelect != ENCODER2_SEL_ABZ_HALL) // QEP增量编码器
		{
			Timer5_Disable();
		}
	}
	else if (mcEncoder.TypeSelect == ENCODER2_SEL_ABZ ||
		mcEncoder.TypeSelect == ENCODER2_SEL_ABZ_HALL) // QEP增量编码器
	{
		Timer5_Enable();
		
		if (mcEncoder.LoadTypeSelect != ENCODER_SEL_ABZ &&
			mcEncoder.LoadTypeSelect != ENCODER_SEL_ABZ_HALL) // QEP增量编码器
		{
			Timer2_Disable();
		}
	}
	else
	{
		if (mcEncoder.LoadTypeSelect == ENCODER2_SEL_ABZ ||
			mcEncoder.LoadTypeSelect == ENCODER2_SEL_ABZ_HALL) // QEP增量编码器
		{
			Timer2_Disable();
		}
		else if (mcEncoder.LoadTypeSelect == ENCODER_SEL_ABZ ||
			mcEncoder.LoadTypeSelect == ENCODER_SEL_ABZ_HALL) // QEP增量编码器
		{
			Timer5_Disable();
		}
		else
		{
			Timer2_Disable();
			Timer5_Disable();
		}
	}
#endif

#if ENCODER_SEL_TMG_ENABLED > 0
	if (mcEncoder.TypeSelect == ENCODER_SEL_TMG_ABS_SIN || // TMG单圈绝对值解码
		mcEncoder.TypeSelect == ENCODER_SEL_TMG_ABS_MUL || // TMG多圈绝对值解码
		mcEncoder.TypeSelect == ENCODER_SEL_TMG_INC)// TMG增量式解码
	{
		TMG_Encoder_Enable();
	}
	else
	{
		TMG_Encoder_Disable();
	}
#endif

#if ENCODER_SEL_BISS_ENABLED > 0
	if (mcEncoder.TypeSelect == ENCODER_SEL_BISS)// BiSS编码器
	{
		memset(&mcEncoder.BiSS, 0, sizeof(BiSS_TypeDef));
		BiSS_Encoder_Enable();
	}
	else
	{
		BiSS_Encoder_Disable();
	}
#endif
	
#if ENCODER_SEL_SPI_ENABLED > 0
	if (mcEncoder.TypeSelect == ENCODER_SEL_ABS_CUSTOM1)// SPI编码器
	{
		SPI_Encoder_Enable(ENCSEL_MOTOR);
	}
	else
	{
		if (mcEncoder.LoadTypeSelect != ENCODER_SEL_ABS_CUSTOM1)
			SPI_Encoder_Disable();
	}
#endif
	
#if ENCODER_SEL_SPI2_ENABLED > 0
	if (mcEncoder.TypeSelect == ENCODER_SEL_ABS_CUSTOM2)// SPI2编码器
	{
		SPI2_Encoder_Enable(ENCSEL_MOTOR);
	}
	else
	{
		if (mcEncoder.LoadTypeSelect != ENCODER_SEL_ABS_CUSTOM2)
			SPI2_Encoder_Disable();
	}
#endif
}

/**
 * @brief      输出侧编码器使能函数，根据不同编码器类型自动选择使能去使能
 */
void Encoder_Switch_LoadSide(void)
{
#if (ENCODER_SEL_ABZ_ENABLED > 0) && (HARDWARE_VERSION != HARDWARE_LOWVOL_SERVO_SWITCH)
	if (mcEncoder.LoadTypeSelect == ENCODER2_SEL_ABZ ||
		mcEncoder.LoadTypeSelect == ENCODER2_SEL_ABZ_HALL) // QEP增量编码器
	{
		Timer5_Enable();
		
		if (mcEncoder.TypeSelect != ENCODER_SEL_ABZ &&
			mcEncoder.TypeSelect != ENCODER_SEL_ABZ_HALL) // QEP增量编码器
		{
			Timer2_Disable();
		}
	}
	else if (mcEncoder.LoadTypeSelect == ENCODER_SEL_ABZ ||
		mcEncoder.LoadTypeSelect == ENCODER_SEL_ABZ_HALL) // QEP增量编码器
	{
		Timer2_Enable();
#ifdef SLRE_PIN
		clr_csr(SLRE_GPIO, SLRE_PIN);							// 拉低SL的RE脚
#endif
#ifdef MARE_PIN
		clr_csr(MARE_GPIO, MARE_PIN);							// 拉低MA的RE脚
#endif

		if (mcEncoder.TypeSelect != ENCODER2_SEL_ABZ &&
			mcEncoder.TypeSelect != ENCODER2_SEL_ABZ_HALL) // QEP增量编码器
		{
			Timer5_Disable();
		}

	}
	else
	{
		if (mcEncoder.TypeSelect == ENCODER2_SEL_ABZ ||
			mcEncoder.TypeSelect == ENCODER2_SEL_ABZ_HALL) // QEP增量编码器
		{
			Timer2_Disable();
		}
		else if (mcEncoder.TypeSelect == ENCODER_SEL_ABZ ||
			mcEncoder.TypeSelect == ENCODER_SEL_ABZ_HALL) // QEP增量编码器
		{
			Timer5_Disable();
		}
		else
		{
			Timer2_Disable();
			Timer5_Disable();
		}
	}
#endif
	
#if ENCODER_SEL_SPI_ENABLED > 0
	if (mcEncoder.LoadTypeSelect == ENCODER_SEL_ABS_CUSTOM1)// SPI编码器
	{
		SPI_Encoder_Enable(ENCSEL_LOAD);
	}
	else
	{
		if (mcEncoder.TypeSelect != ENCODER_SEL_ABS_CUSTOM1)
			SPI_Encoder_Disable();
	}
#endif
	
#if ENCODER_SEL_SPI2_ENABLED > 0
	if (mcEncoder.LoadTypeSelect == ENCODER_SEL_ABS_CUSTOM2)// SPI2编码器
	{
		SPI2_Encoder_Enable(ENCSEL_LOAD);
	}
	else
	{
		if (mcEncoder.TypeSelect != ENCODER_SEL_ABS_CUSTOM2)
			SPI2_Encoder_Disable();
	}
#endif

#if ENCODER_SEL_PWM_ENABLED > 0
	if (mcEncoder.LoadTypeSelect == ENCODER_SEL_ABS_CUSTOM1)// PWM编码器
	{
		PWM_Encoder_Enable();
	}
	else
	{
		PWM_Encoder_Disable();
	}
#endif

}

/**
 * @brief      编码器参数更新，如类型、时钟频率、分辨率、滤波等
 */
void Encoder_Update(void)
{
	uint32 EncoderComp_DelayTs = 0;
		
	if (mcEncoder.TypeSelect != (int16)usSRegHoldBuf[ENCTYPE])
	{
		mcEncoder.TypeSelect = (int16)usSRegHoldBuf[ENCTYPE];  // Motor-Side encoder type
		Encoder_Switch();
	}

	
	if (mcEncoder.LoadTypeSelect != (int16)usSRegHoldBuf[SFBENCTYPE])
	{
		mcEncoder.LoadTypeSelect = (int16)usSRegHoldBuf[SFBENCTYPE];  // Load-Side encoder type
		Encoder_Switch_LoadSide();
	}
	
	switch (mcEncoder.TypeSelect)
	{
#if ENCODER_SEL_ABZ_ENABLED > 0
	case ENCODER_SEL_ABZ: // QEP增量编码器
	case ENCODER_SEL_ABZ_HALL:
#if (HARDWARE_VERSION != HARDWARE_LOWVOL_SERVO_SWITCH)
		if ((uint16)mcEncoder.AqbFilt != usSRegHoldBuf[AQBFILT])
		{
			mcEncoder.AqbFilt = usSRegHoldBuf[AQBFILT];
			Timer2_Filter_Update(usSRegHoldBuf[AQBFILT]);
		}
#endif
		EncoderComp_DelayTs = ELEANG_DELAYTS;
		// M/MT法选择  0:M法  1:MT法
		if (GetReg(usSRegHoldBuf[DRIVESWITCH], SW_MTMODE))
		{
			set_csr(DRV1_FCR4, MMT_SEL);			
		}
		else
		{
			clr_csr(DRV1_FCR4, MMT_SEL);
		}
		break;
#endif

#if ENCODER_SEL_TMG_ENABLED > 0
	case ENCODER_SEL_TMG_ABS_SIN: // TMG单圈绝对值解码
	case ENCODER_SEL_TMG_ABS_MUL: // TMG多圈绝对值解码
	case ENCODER_SEL_TMG_INC: // TMG增量式解码
		TMG_Encoder_Update();
		clr_csr(DRV1_FCR4, MMT_SEL);			// M/MT法选择  0:M法  1:MT法
		break;
#endif

#if ENCODER_SEL_BISS_ENABLED > 0
	case ENCODER_SEL_BISS: // BiSS编码器
		BiSS_Encoder_Update();
		EncoderComp_DelayTs = (ELEANG_DELAYTS + BISS_DELAYTS) >> 5;
		clr_csr(DRV1_FCR4, MMT_SEL);			// M/MT法选择  0:M法  1:MT法
		break;
#endif
		
#if ENCODER_SEL_SPI_ENABLED > 0
	case ENCODER_SEL_ABS_CUSTOM1: // SPI编码器
		SPI_Encoder_Update();
		EncoderComp_DelayTs = ELEANG_DELAYTS; // (ELEANG_DELAYTS + BISS_DELAYTS) >> 5;
		clr_csr(DRV1_FCR4, MMT_SEL);			// M/MT法选择  0:M法  1:MT法
		break;
#endif
		
#if ENCODER_SEL_SPI2_ENABLED > 0
	case ENCODER_SEL_ABS_CUSTOM2: // SPI2编码器
		SPI2_Encoder_Update();
		EncoderComp_DelayTs = ELEANG_DELAYTS; // (ELEANG_DELAYTS + BISS_DELAYTS) >> 5;
		clr_csr(DRV1_FCR4, MMT_SEL);			// M/MT法选择  0:M法  1:MT法
		break;
#endif
		
//#if ENCODER_SEL_PWM_ENABLED > 0
//	case ENCODER_SEL_ABS_CUSTOM1: // PWM编码器
//		PWM_Encoder_Update();
//		EncoderComp_DelayTs = ELEANG_DELAYTS; // (ELEANG_DELAYTS + BISS_DELAYTS) >> 5;
//		clr_csr(DRV1_FCR4, MMT_SEL);			// M/MT法选择  0:M法  1:MT法
//		break;
//#endif

	default:
		EncoderComp_DelayTs = 0;
		clr_csr(DRV1_FCR4, MMT_SEL);			// M/MT法选择  0:M法  1:MT法
		break;
	}
	
#if FUNC_ENCODERCOMP_ENABLED
#if (HARDWARE_VERSION == HARDWARE_LOWVOL_SERVO_SWITCH)
    /* Empty RAM before the host downloads the parameter table. */
    if (!usSRegHoldBuf[MOTORMAXSPEED] ||
        (!GetReg(usSRegHoldBuf[DRIVEMODE], MODE_MOTORTYPE) &&
         !usSRegHoldBuf[PITCH_H] && !usSRegHoldBuf[PITCH_L]))
    {
        mcEncoder.DelayComCoef = 0;
        mcEncoder.ValueMax = 0;
        return;
    }
#endif
	if (GetReg(usSRegHoldBuf[DRIVEMODE], MODE_MOTORTYPE)) // Rotary Motor
	{
		mcEncoder.DelayComCoef = ((uint64)1 << (2 + ENCCOMP_SHIFT)) * 3 * (uint32)usSRegHoldBuf[MOTORMAXSPEED] * EncoderComp_DelayTs * (uint32)usSRegHoldBuf[POLES] / 1000000;
	}
	else
	{
		mcEncoder.DelayComCoef = ((uint64)1 << (2 + ENCCOMP_SHIFT)) * (uint32)usSRegHoldBuf[MOTORMAXSPEED] * EncoderComp_DelayTs / 1000
			/ (((int32)usSRegHoldBuf[PITCH_H] << 16) | (uint16)usSRegHoldBuf[PITCH_L]);
	}

	mcEncoder.ValueMax = ((uint32)10 << 14) / (uint32)usSRegHoldBuf[MOTORMAXSPEED];
#endif

}


/**
 * @brief      获取编码器读数
 * @param[in]  pEncPos    Encoder value, 32 bit
 * @param[in]  pEncMulti    Encoder multiturn value, 32 bits
 * @param[in]  pEncDiff    return Encoder difference value of adjacent time
 * @param[in]  pErrCode    return Encoder error
 */
void Encoder_GetPos(int32* pEncPos, int32* pEncMulti, int16* pEncDiff, uint16* pErrCode)
{
	int32 EncDiff;										    // 前后两个时刻的编码器差值

	mcEncoder.EncPosLatch = mcEncoder.EncPos;
	
	switch (mcEncoder.TypeSelect)
	{
#if ENCODER_SEL_ABZ_ENABLED > 0
	case ENCODER_SEL_ABZ: // QEP增量编码器
	case ENCODER_SEL_ABZ_HALL:
#if (HARDWARE_VERSION == HARDWARE_LOWVOL_SERVO_SWITCH)
		mcEncoder.EncPos = Rdc_Encoder_GetPos(); // 片内磁编码器
#else
		mcEncoder.EncPos = read_csr(TIM2_QEP_MNUM);
#endif
		mcEncoder.ErrCode = 0;
		break;
	case ENCODER2_SEL_ABZ: // QEP增量编码器
	case ENCODER2_SEL_ABZ_HALL:
		mcEncoder.EncPos = read_csr(TIM5_QEP_MNUM);
		mcEncoder.ErrCode = 0;
		break;
#endif

#if ENCODER_SEL_TMG_ENABLED > 0
	case ENCODER_SEL_TMG_ABS_SIN: // TMG单圈绝对值解码
		mcEncoder.ErrCode = TMG_Encoder_GetSingleAbsPos(&mcEncoder.EncPos);
		break;

	case ENCODER_SEL_TMG_ABS_MUL: // TMG多圈绝对值解码
		if (mcEncoder.TMG.ClearMultiFlag == 0)
		{
			mcEncoder.ErrCode = TMG_Encoder_GetMultiAbsPos(&mcEncoder.EncPos);
		}
		else
		{
			TMG_Encoder_Reset(ID_C);
			mcEncoder.TMG.ClearMultiCounter++;
			if (mcEncoder.TMG.ClearMultiCounter == 16)
			{
				mcEncoder.TMG.ClearMultiCounter = 0;
				mcEncoder.TMG.ClearMultiFlag = 0;
			}
		}
		break;

	case ENCODER_SEL_TMG_INC: // TMG增量式解码
		mcEncoder.ErrCode = TMG_Encoder_GetSingleAbsPos(&mcEncoder.EncPos);
		break;
#endif

#if ENCODER_SEL_BISS_ENABLED > 0
	case ENCODER_SEL_BISS: // BiSS编码器
		mcEncoder.ErrCode = BiSS_Encoder_GetPos(&mcEncoder.EncPos);
		break;
#endif
		
#if ENCODER_SEL_HALLSONLY_ENABLED > 0
	case ENCODER_SEL_HALLS_ONLY: // 纯霍尔
		mcEncoder.EncPos = UpdateHallsOnlyAngle();
		mcEncoder.ErrCode = 0;
		break;
#endif
	
#if ENCODER_SEL_SPI_ENABLED > 0
	case ENCODER_SEL_ABS_CUSTOM1: // SPI编码器
		mcEncoder.ErrCode = SPI_Encoder_GetPos(&mcEncoder.EncPos);
		break;
#endif
		
#if ENCODER_SEL_SPI2_ENABLED > 0
	case ENCODER_SEL_ABS_CUSTOM2: // SPI2编码器
		mcEncoder.ErrCode = SPI2_Encoder_GetPos(&mcEncoder.EncPos);
		break;
#endif
		
	default:
		mcEncoder.EncPos = 0;
		mcEncoder.ErrCode = 0;
		break;
	}

	// 外环编码器更新位置
	switch (mcEncoder.LoadTypeSelect)
	{
#if ENCODER_SEL_ABZ_ENABLED > 0
	case ENCODER_SEL_ABZ: // QEP增量编码器
	case ENCODER_SEL_ABZ_HALL:
		mcEncoder.LoadQepPos = read_csr(TIM2_QEP_MNUM);
		usSRegInBuf[SFBENCERR] = 0;
		break;
	case ENCODER2_SEL_ABZ: // QEP增量编码器
	case ENCODER2_SEL_ABZ_HALL:
		mcEncoder.LoadQepPos = read_csr(TIM5_QEP_MNUM);
		usSRegInBuf[SFBENCERR] = 0;
		break;
#endif
	
#if ENCODER_SEL_SPI_ENABLED > 0
	case ENCODER_SEL_ABS_CUSTOM1: // SPI编码器
		usSRegInBuf[SFBENCERR] = SPI_Encoder_GetPos(&mcEncoder.LoadQepPos);
		break;
#endif
		
#if ENCODER_SEL_SPI2_ENABLED > 0
	case ENCODER_SEL_ABS_CUSTOM2: // SPI编码器
		usSRegInBuf[SFBENCERR] = SPI2_Encoder_GetPos(&mcEncoder.LoadQepPos);
		break;
#endif
		
#if ENCODER_SEL_PWM_ENABLED > 0
	case ENCODER_SEL_ABS_CUSTOM1: // PWM编码器
		usSRegInBuf[SFBENCERR] = PWM_Encoder_GetPos(&mcEncoder.LoadQepPos);
		break;
#endif
		
	default:
		mcEncoder.LoadQepPos = 0;
		usSRegInBuf[SFBENCERR] = 0;
		break;
	}
	
#if ENCODER_SEL_TMG_ENABLED > 0
	// 多摩川电机刚上电时忽略报错
	if (mcEncoder.TMG.TmgTimeOutFlag < 5000 && (mcEncoder.TypeSelect == ENCODER_SEL_TMG_ABS_SIN || 
		mcEncoder.TypeSelect == ENCODER_SEL_TMG_ABS_MUL || mcEncoder.TypeSelect == ENCODER_SEL_TMG_INC))
	{
		mcEncoder.ErrCode = 0;
		mcEncoder.TMG.TmgTimeOutFlag++;
	}
#endif
	
	EncDiff = mcEncoder.EncPos - mcEncoder.EncPosLatch;

	// turn encoder data to 64 bit
	{
		uint32 elecAngMW = 0;
		memcpy(&elecAngMW, &usSRegHoldBuf[ELECANGMW_L], sizeof(elecAngMW));
		if (elecAngMW != 0 && mcEncoder.TypeSelect != ENCODER_SEL_HALLS_ONLY)
		{
			if (mcEncoder.EncPos > mcEncoder.EncPosLatch && EncDiff < 0)
				mcEncoder.MultiHigh--;
			else if (mcEncoder.EncPosLatch > mcEncoder.EncPos && EncDiff > 0)
				mcEncoder.MultiHigh++;
		}
	}

	*pEncPos = mcEncoder.EncPos;
	*pEncMulti = mcEncoder.MultiHigh;
	*pEncDiff = (int16)EncDiff;
	*pErrCode = mcEncoder.ErrCode;
}
