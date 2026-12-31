/* 兼容头：原舵机代码按 fu7502.h 引用，映射到 FU7381 库 */
#ifndef __FU7502_COMPAT_H__
#define __FU7502_COMPAT_H__
#include <stdbool.h>
#include <string.h>
#include <stddef.h>
#include "FU7381.h"

/* 寄存器/位改名映射（FU7502 -> FU7381） */
#define BISS_AUTO_EN        BISSAUTOEN
#define CMPCT               CMPCT0
#define DAC_DR0             DAC0_DR
#define DAC_DR1             DAC1_DR
#define DAC_DR2             DAC2_DR
#define EXT0IE              EXTI0IE
#define EXT0IF              EXTI0IF
#define EXT1IE              EXTI1IE
#define EXT1IF              EXTI1IF
#define EXT2IE              EXTI2IE
#define EXT2IF              EXTI2IF
#define LOCK_MD             LOCKMD
#define PER_MD              PERMD
#define PL_MD               PLMD
#define ODCIF_IF            ODCIFIF
#define LUT_EN              LUTEN_N
#define SF_AUTO_EN          AUTO_EN
#define SFRCT               SFRECT
#define SFRCT2              SFRECT2
#define SYSTEN              SYSTIE
#define DTCT                DTCT0

#endif
