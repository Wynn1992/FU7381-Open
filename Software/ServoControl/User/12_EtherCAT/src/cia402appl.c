/**
\addtogroup CiA402appl CiA402 Sample Application
@{
*/

/**
\file cia402appl.c
\author EthercatSSC@beckhoff.com
\brief Implementation
This file contains all ciA402 specific functions

\version 5.11

<br>Changes to version V5.10:<br>
V5.11 ECAT11: create application interface function pointer, add eeprom emulation interface functions<br>
<br>Changes to version V5.01:<br>
V5.10 CIA402 1: Update complete access handling for 0xF030<br>
V5.10 ECAT6: Add "USE_DEFAULT_MAIN" to enable or disable the main function<br>
<br>Changes to version V5.0:<br>
V5.01 ESC2: Add missed value swapping<br>
<br>Changes to version V4.40:<br>
V5.0 CIA402 1: Syntax bugfix in dummy motion controller<br>
V5.0 CIA402 2: Handle 0xF030/0xF050 in correlation do PDO assign/mapping objects<br>
V5.0 CIA402 3: Trigger dummy motion controller if valid mode of operation is set.<br>
V5.0 CIA402 4: Change Axes structure handling and resources allocation.<br>
V5.0 ECAT2: Create generic application interface functions. Documentation in Application Note ET9300.<br>
<br>Changes to version V4.30:<br>
V4.40 CoE 6: add AL Status code to Init functions<br>
V4.40 CIA402 2: set motion control trigger depending on "Synchronisation", "mode of operation" and "cycle time"<br>
V4.40 CIA402 1: change behaviour and name of bit12 of the status word (0x6041) (WG CIA402 24.02.2010)<br>
V4.30 : create file (state machine; handling state transition options; input feedback)
*/

/*-----------------------------------------------------------------------------------------
------
------    Includes
------
-----------------------------------------------------------------------------------------*/
#include "ecat_def.h"
#include "stdio.h"

#if CiA402_DEVICE

/* ECATCHANGE_START(V5.11) ECAT11*/
#include "applInterface.h"
/* ECATCHANGE_END(V5.11) ECAT11*/

#include "coeappl.h"

#define _CiA402_
#include "cia402appl.h"
#undef _CiA402_

#include <Myproject.h>


/*--------------------------------------------------------------------------------------
------
------    local types and defines
------
--------------------------------------------------------------------------------------*/

/*-----------------------------------------------------------------------------------------
------
------    local variables and constants
------
-----------------------------------------------------------------------------------------*/
TCiA402Axis LocalAxes[MAX_AXES];



UINT8 CiA402_LocalError_OnceFlag = 0;		// 0-清零后方可再次检测故障, 1-发生故障后置一

INT32 CiA402_TargetVelocity = 0;			// 0x60FF 速度给定，通讯变量传递给电机控制
INT32 CiA402_TargetPosition = 0;			// 0x607A 位置给定，通讯变量传递给电机控制
INT16 CiA402_TargetTorque = 0;				// 0x6071 电流给定，通讯变量传递给电机控制

UINT32 CiA402_ProfileVel = 0;				// 0x6081 轮廓速度
UINT32 CiA402_ProfileAcc = 0;				// 0x6083 轮廓加速度
//UINT32 CiA402_ProfileDec = 0;				// 0x6084 轮廓减速度
/*-----------------------------------------------------------------------------------------
------
------    application specific functions
------
-----------------------------------------------------------------------------------------*/

/////////////////////////////////////////////////////////////////////////////////////////
/**
\return    0               Init CiA402 device successful
ALSTATUSCODE_XX Init CiA402 device failed

\brief    This function initializes the Axes structures
*////////////////////////////////////////////////////////////////////////////////////////
UINT16 CiA402_Init(void)
{
	UINT16 result = 0;
	UINT16 AxisCnt = 0;
	UINT16 j = 0;
	UINT32 ObjectOffset = 0x800;
	UINT8 PDOOffset = 0x10;

	for (AxisCnt = 0; AxisCnt < MAX_AXES; AxisCnt++)
	{
		/*Reset Axis buffer*/
		HMEMSET(&LocalAxes[AxisCnt], 0, SIZEOF(TCiA402Axis));

		LocalAxes[AxisCnt].bAxisIsActive = FALSE;
		LocalAxes[AxisCnt].bBrakeApplied = TRUE;
		LocalAxes[AxisCnt].bLowLevelPowerApplied = TRUE;
		LocalAxes[AxisCnt].bHighLevelPowerApplied = FALSE;
		LocalAxes[AxisCnt].bAxisFunctionEnabled = FALSE;
		LocalAxes[AxisCnt].bConfigurationAllowed = TRUE;

		LocalAxes[AxisCnt].i16State = STATE_NOT_READY_TO_SWITCH_ON;
		LocalAxes[AxisCnt].u16PendingOptionCode = 0x00;

		LocalAxes[AxisCnt].fCurPosition = 0;
		LocalAxes[AxisCnt].u32CycleTime = 0;


		/***********************************
		init objects
		*************************************/

		/*set default values*/
		HMEMCPY(&LocalAxes[AxisCnt].Objects, &DefCiA402ObjectValues, CIA402_OBJECTS_SIZE);

		/***set Object offset to PDO entries***/

		/*csv/csp RxPDO*/
		for (j = 0; j < LocalAxes[AxisCnt].Objects.sRxPDOMap0.u16SubIndex0; j++)
			LocalAxes[AxisCnt].Objects.sRxPDOMap0.aEntries[j] += AxisCnt * (ObjectOffset << 16);

		/*csp RxPDO*/
		for (j = 0; j < LocalAxes[AxisCnt].Objects.sRxPDOMap1.u16SubIndex0; j++)
			LocalAxes[AxisCnt].Objects.sRxPDOMap1.aEntries[j] += AxisCnt * (ObjectOffset << 16);

		/*csv RxPDO*/
		for (j = 0; j < LocalAxes[AxisCnt].Objects.sRxPDOMap2.u16SubIndex0; j++)
			LocalAxes[AxisCnt].Objects.sRxPDOMap2.aEntries[j] += AxisCnt * (ObjectOffset << 16);


		/*csv/csp TxPDO*/
		for (j = 0; j < LocalAxes[AxisCnt].Objects.sTxPDOMap0.u16SubIndex0; j++)
			LocalAxes[AxisCnt].Objects.sTxPDOMap0.aEntries[j] += AxisCnt * (ObjectOffset << 16);

		/*csp TxPDO*/
		for (j = 0; j < LocalAxes[AxisCnt].Objects.sTxPDOMap1.u16SubIndex0; j++)
			LocalAxes[AxisCnt].Objects.sTxPDOMap1.aEntries[j] += AxisCnt * (ObjectOffset << 16);

		/*csv TxPDO*/
		for (j = 0; j < LocalAxes[AxisCnt].Objects.sTxPDOMap2.u16SubIndex0; j++)
			LocalAxes[AxisCnt].Objects.sTxPDOMap2.aEntries[j] += AxisCnt * (ObjectOffset << 16);

#if 1
		/***********************************
		init objects dictionary entries
		*************************************/
		//        LocalAxes[AxisCnt].ObjDic = (TOBJECT *) ALLOCMEM(SIZEOF(DefCiA402AxisObjDic));

		LocalAxes[AxisCnt].ObjDic = DefCiA402AxisObjDic;

#endif
		//        HMEMCPY(LocalAxes[AxisCnt].ObjDic,&DefCiA402AxisObjDic,SIZEOF(DefCiA402AxisObjDic));
		{
			TOBJECT OBJMEM * pDiCEntry = LocalAxes[AxisCnt].ObjDic;

			/*adapt Object index and assign Var pointer*/
			while (pDiCEntry->Index != 0xFFFF)
			{

				switch (pDiCEntry->Index)
				{
				case 0x1600:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.sRxPDOMap0;
					break;
				case 0x1601:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.sRxPDOMap1;
					break;
				case 0x1602:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.sRxPDOMap2;
					break;
				case 0x1A00:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.sTxPDOMap0;
					break;
				case 0x1A01:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.sTxPDOMap1;
					break;
				case 0x1A02:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.sTxPDOMap2;
					break;
				case 0x603F:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objErrorCode;
					break;
				case 0x6040:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objControlWord;
					break;
				case 0x6041:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objStatusWord;
					break;
				case 0x605A:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objQuickStopOptionCode;
					break;
				case 0x605B:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objShutdownOptionCode;
					break;
				case 0x605C:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objDisableOperationOptionCode;
					break;
				case 0x605E:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objFaultReactionCode;
					break;
				case 0x6060:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objModesOfOperation;
					break;
				case 0x6061:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objModesOfOperationDisplay;
					break;
				case 0x6064:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objPositionActualValue;
					break;
				case 0x606C:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objVelocityActualValue;
					break;
				case 0x6071:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objTargetTorque;
					break;
				case 0x6077:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objTorqueActualValue;
					break;
				case 0x607A:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objTargetPosition;
					break;
#if ECAT_HOME_ENABLED
				case 0x607C:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objHomeOffset;
					break;
#endif // #if ECAT_HOME_ENABLED
//				case 0x607D:
//					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objSoftwarePositionLimit;
//					break;
				case 0x6081:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objProfileVelocity;
					break;
				case 0x6083:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objProfileAcceleration;
					break;
				case 0x6084:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objProfileDeceleration;
					break;
//				case 0x6085:
//					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objQuickStopDeclaration;
//					break;
//				case 0x6087:
//					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objTorqueSlope;
//					break;
#if ECAT_HOME_ENABLED
				case 0x6098:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objHomeMethod;
					break;
				case 0x6099:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objHomeSpeed;
					break;
				case 0x609A:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objHomeAcceleration;
					break;
#endif // #if ECAT_HOME_ENABLED
#if ECAT_PROBE_ENABLED
				case 0x60B8:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objProbeFunction;
					break;
				case 0x60B9:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objProbeStatus;
					break;
				case 0x60BA:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objProbe1PositionPositive;
					break;
//				case 0x60BC:
//					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objProbe2PositionPositive;
//					break;
				case 0x60FD:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objDigitalInputs;
					break;
#endif // #if ECAT_PROBE_ENABLED
//				case 0x60C2:
//					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objInterpolationTimePeriod;
//					break;
				case 0x60FF:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objTargetVelocity;
					break;
				case 0x6502:
					pDiCEntry->pVarPtr = &LocalAxes[AxisCnt].Objects.objSupportedDriveModes;
					break;

				default:
					break;
				}//switch(pDiCEntry->Index)

				/*increment object index*/
				if (pDiCEntry->Index >= 0x1400 && pDiCEntry->Index <= 0x1BFF)    //PDO region
					pDiCEntry->Index += AxisCnt * PDOOffset;
				else
					pDiCEntry->Index += AxisCnt * (UINT16) ObjectOffset;

				pDiCEntry++;
			}//while(pDiCEntry->Index != 0xFFFF)

		}
	}// for "all active axes"

	return result;
}
/////////////////////////////////////////////////////////////////////////////////////////
/**
\brief    CiA402_DeallocateAxis
\brief    Remove all allocated axes resources
*////////////////////////////////////////////////////////////////////////////////////////
void CiA402_DeallocateAxis(void)
{
	UINT8 cnt = 0;

	for (cnt = 0; cnt < MAX_AXES; cnt++)
	{
		/*Remove object dictionary entries*/
		if (LocalAxes[cnt].ObjDic != NULL)
		{
			TOBJECT OBJMEM * pEntry = LocalAxes[cnt].ObjDic;

			while (pEntry->Index != 0xFFFF)
			{
				COE_RemoveDicEntry(pEntry->Index);

				pEntry++;
			}

			//        FREEMEM(LocalAxes[cnt].ObjDic);
		}

		nPdOutputSize = 0;
		nPdInputSize = 0;

	}

}
/////////////////////////////////////////////////////////////////////////////////////////
/**
\brief    CiA402-Statemachine
This function handles the state machine for devices using the CiA402 profile.
called cyclic from MainLoop()
All described transition numbers are referring to the document
"ETG Implementation Guideline for the CiA402 Axis Profile" located on the EtherCAT.org download section

*////////////////////////////////////////////////////////////////////////////////////////

void CiA402_StateMachine(void)
{
	TCiA402Axis* pCiA402Axis;

	UINT16 StatusWord = 0;
	UINT16 ControlWord6040 = 0;
	static uint16_t ControlWordLatch = 0, ControlState = 0;
	UINT16 counter = 0;

	for (counter = 0; counter < MAX_AXES; counter++)
	{
		if (!LocalAxes[counter].bAxisIsActive)
		{
			continue;
		}

		pCiA402Axis = &LocalAxes[counter];
		StatusWord = pCiA402Axis->Objects.objStatusWord;
		ControlWord6040 = pCiA402Axis->Objects.objControlWord;

		/*clear statusword state and controlword processed complete bits*/
		StatusWord &= ~(STATUSWORD_STATE_MASK | STATUSWORD_REMOTE);

		/*skip state state transition if the previous transition is pending*/
		if (pCiA402Axis->u16PendingOptionCode != 0x0)
		{
			return;
		}
		/*skip transition 1 and 2*/
		if (pCiA402Axis->i16State < STATE_READY_TO_SWITCH_ON && nAlStatus == STATE_OP)
			pCiA402Axis->i16State = STATE_READY_TO_SWITCH_ON;
		
		switch (pCiA402Axis->i16State)
		{
		case STATE_NOT_READY_TO_SWITCH_ON:
			StatusWord |= (STATUSWORD_STATE_NOTREADYTOSWITCHON);
			if (nAlStatus == STATE_OP)
			{
				// Automatic transition -> Communication shall be activated
				pCiA402Axis->i16State = STATE_SWITCH_ON_DISABLED; // Transition 1
			}
			else
			{
				/*
				CiA402 statemachine shall stay in "STATE_NOT_READY_TO_SWITCH_ON" if EtherCAT state is not OP.
				*/
				pCiA402Axis->i16State = STATE_NOT_READY_TO_SWITCH_ON; // stay in current state
			}

			break;
		case STATE_SWITCH_ON_DISABLED:
			StatusWord |= (STATUSWORD_STATE_SWITCHEDONDISABLED);
			if ((ControlWord6040 & CONTROLWORD_COMMAND_SHUTDOWN_MASK) == CONTROLWORD_COMMAND_SHUTDOWN)
			{
				pCiA402Axis->i16State = STATE_READY_TO_SWITCH_ON; // Transition 2
			}
			break;
		case STATE_READY_TO_SWITCH_ON:
			StatusWord |= (STATUSWORD_STATE_READYTOSWITCHON);
			if (((ControlWord6040 & CONTROLWORD_COMMAND_QUICKSTOP_MASK) == CONTROLWORD_COMMAND_QUICKSTOP)
				|| ((ControlWord6040 & CONTROLWORD_COMMAND_DISABLEVOLTAGE_MASK) == CONTROLWORD_COMMAND_DISABLEVOLTAGE))
			{
				pCiA402Axis->i16State = STATE_SWITCH_ON_DISABLED; // Transition 7
			}
			else if (((ControlWord6040 & CONTROLWORD_COMMAND_SWITCHON_MASK) == CONTROLWORD_COMMAND_SWITCHON) ||
				((ControlWord6040 & CONTROLWORD_COMMAND_SWITCHON_ENABLEOPERATION_MASK) == CONTROLWORD_COMMAND_SWITCHON_ENABLEOPERATION))
			{
				pCiA402Axis->i16State = STATE_SWITCHED_ON;           // Transition 3
			}
			break;
		case STATE_SWITCHED_ON:
			StatusWord |= (STATUSWORD_STATE_SWITCHEDON);

			if ((ControlWord6040 & CONTROLWORD_COMMAND_SHUTDOWN_MASK) == CONTROLWORD_COMMAND_SHUTDOWN)
			{
				pCiA402Axis->i16State = STATE_READY_TO_SWITCH_ON; // Transition 6

			}
			else if (((ControlWord6040 & CONTROLWORD_COMMAND_QUICKSTOP_MASK) == CONTROLWORD_COMMAND_QUICKSTOP
				|| (ControlWord6040 & CONTROLWORD_COMMAND_DISABLEVOLTAGE_MASK) == CONTROLWORD_COMMAND_DISABLEVOLTAGE))
			{
				pCiA402Axis->i16State = STATE_SWITCH_ON_DISABLED; // Transition 10

			}
			else if ((ControlWord6040 & CONTROLWORD_COMMAND_ENABLEOPERATION_MASK) == CONTROLWORD_COMMAND_ENABLEOPERATION)
			{
				pCiA402Axis->i16State = STATE_OPERATION_ENABLED;  // Transition 4
				//The Axis function shall be enabled and all internal set-points cleared.

				// 伺服使能
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_CLEARERR, 0);
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_DISABLE, 0);
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_ENABLE, CTRL_ENABLE);
			}
			break;
		case STATE_OPERATION_ENABLED:
			StatusWord |= (STATUSWORD_STATE_OPERATIONENABLED);

			if ((ControlWord6040 & CONTROLWORD_COMMAND_DISABLEOPERATION_MASK) == CONTROLWORD_COMMAND_DISABLEOPERATION)
			{
				// 伺服失能 by victor 20230411
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_DISABLE, CTRL_DISABLE);
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_ENABLE, 0);

				if (pCiA402Axis->Objects.objDisableOperationOptionCode != DISABLE_DRIVE)
				{
					/*disable operation pending*/
					pCiA402Axis->u16PendingOptionCode = 0x605C; //STATE_TRANSITION (STATE_OPERATION_ENABLED,STATE_SWITCHED_ON);
					return;
				}
				pCiA402Axis->i16State = STATE_SWITCHED_ON;				// Transition 5
			}
			else if ((ControlWord6040 & CONTROLWORD_COMMAND_QUICKSTOP_MASK) == CONTROLWORD_COMMAND_QUICKSTOP)
			{
				// 伺服失能 by victor 20230411
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_DISABLE, CTRL_DISABLE);
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_ENABLE, 0);

				pCiA402Axis->i16State = STATE_QUICK_STOP_ACTIVE;		// Transition 11
			}
			else if ((ControlWord6040 & CONTROLWORD_COMMAND_SHUTDOWN_MASK) == CONTROLWORD_COMMAND_SHUTDOWN)
			{
				// 伺服失能 by victor 20230411
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_DISABLE, CTRL_DISABLE);
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_ENABLE, 0);

				if (pCiA402Axis->Objects.objShutdownOptionCode != DISABLE_DRIVE)
				{
					/*shutdown operation required*/
					pCiA402Axis->u16PendingOptionCode = 0x605B;			//STATE_TRANSITION (STATE_OPERATION_ENABLED,STATE_READY_TO_SWITCH_ON);
					return;
				}

				pCiA402Axis->i16State = STATE_READY_TO_SWITCH_ON;		// Transition 8
			}
			else if ((ControlWord6040 & CONTROLWORD_COMMAND_DISABLEVOLTAGE_MASK) == CONTROLWORD_COMMAND_DISABLEVOLTAGE)
			{
				// 伺服失能 by victor 20230411
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_DISABLE, CTRL_DISABLE);
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_ENABLE, 0);

				pCiA402Axis->i16State = STATE_SWITCH_ON_DISABLED;		// Transition 9
			}
			// PROFILE_POSITION_MODE
			else if (usSRegInBuf[FBOPMODE] == PROFILE_POSITION_MODE)
			{
				if (((ControlWord6040 & CONTROLWORD_COMMAND_STARTMOVE_MASK) == CONTROLWORD_COMMAND_STARTMOVE) && // 开始运动上升沿
					((ControlWordLatch & CONTROLWORD_COMMAND_STARTMOVE_MASK) != CONTROLWORD_COMMAND_STARTMOVE))
				{
					StatusWord &= ~STATUSWORD_TARGET_REACHED;
					StatusWord &= ~STATUSWORD_FOLLOWINGERROR;
					StatusWord |= STATUSWORD_TARGETPOS_ACK;

					// 更新运动参数
					usSRegHoldBuf[PROFILEMOVDIS_H] = pCiA402Axis->Objects.objTargetPosition >> 16;
					usSRegHoldBuf[PROFILEMOVDIS_L] = pCiA402Axis->Objects.objTargetPosition;

					int32 i32FbNum = (((int32)usSRegHoldBuf[FBNUM_H] << 16) + usSRegHoldBuf[FBNUM_L]);
					int16 i16FbDen = usSRegHoldBuf[FBDEN];
					if (i32FbNum <= 0)
						i32FbNum = 1;
					if (i16FbDen <= 0)
						i16FbDen = 1;


					// velocity pulse/s->rpm
					int64 i64Temp = pCiA402Axis->Objects.objProfileVelocity;
					if (i64Temp != 0)
					{
						if (GetReg(usSRegHoldBuf[DRIVEMODE], MODE_MOTORTYPE)) // Rotary Motor
							i64Temp = i64Temp * 60;
						i64Temp = i64Temp * i16FbDen / i32FbNum;
						usSRegHoldBuf[PROFILEMAXVEL] = MAX_MIN_LMT(i64Temp, usSRegHoldBuf[MOTORMAXSPEED], 1);
					}

					// Acc
					i64Temp = pCiA402Axis->Objects.objProfileAcceleration;
					if (i64Temp != 0)
					{
						i64Temp = i64Temp * i16FbDen / i32FbNum;
						i64Temp = MAX_MIN_LMT(i64Temp, 2147483647, 1);
						usSRegHoldBuf[PROFILEMAXACC_H] = i64Temp >> 16;
						usSRegHoldBuf[PROFILEMAXACC_L] = i64Temp;
					}


					// 相对/绝对运动
					if ((ControlWord6040 & CONTROLWORD_COMMAND_REL_POS_MASK) == CONTROLWORD_COMMAND_REL_POS)
					{
						ClrBit(usSRegHoldBuf[PROFILECTRL], PROF_PROFILEABS);
					}
					else
					{
						SetBit(usSRegHoldBuf[PROFILECTRL], PROF_PROFILEABS);
					}

					// 不重复走/不来回走
					ClrBit(usSRegHoldBuf[PROFILECTRL], PROF_PROFILERND);
					ClrBit(usSRegHoldBuf[PROFILECTRL], PROF_PROFILEREP);

					ControlState = 1;
				}
				else if (((ControlWord6040 & CONTROLWORD_COMMAND_STARTMOVE_MASK) == CONTROLWORD_COMMAND_STARTMOVE) &&
					ControlState == 1 && !GetReg(usSRegInBuf[DRIVESTATUS], STATUS_STOPPED))
				{
					// 开始运动
					ClrBit(usSRegHoldBuf[PROFILECTRL], PROF_MOTIONEN);
					ControlState = 2;
				}
				else if (((ControlWord6040 & CONTROLWORD_COMMAND_STARTMOVE_MASK) == CONTROLWORD_COMMAND_STARTMOVE) &&
					ControlState == 2 && !GetReg(usSRegInBuf[DRIVESTATUS], STATUS_STOPPED))
				{
					// 开始运动
					SetBit(usSRegHoldBuf[PROFILECTRL], PROF_MOTIONEN);
					ControlState = 3;
				}

				if ((ControlWord6040 & CONTROLWORD_COMMAND_HALT_MASK) == CONTROLWORD_COMMAND_HALT)
				{
					// 停止运动
					ClrBit(usSRegHoldBuf[PROFILECTRL], PROF_MOTIONEN);
					StatusWord |= STATUSWORD_TARGET_REACHED;
					ControlState = 0;
				}

				if (GetReg(usSRegInBuf[DRIVESTATUS], STATUS_INPOS))
				{
					StatusWord |= STATUSWORD_TARGET_REACHED;
				}
				else if (mcFaultSource == FaultOverPosErr)
				{
					StatusWord |= STATUSWORD_FOLLOWINGERROR;
				}
				else
				{
					StatusWord &= ~STATUSWORD_TARGET_REACHED;
					StatusWord &= ~STATUSWORD_FOLLOWINGERROR;
				}
			}
			// PROFILE_VELOCITY_MODE
			else if (usSRegInBuf[FBOPMODE] == PROFILE_VELOCITY_MODE)
			{
				if (ControlState == 0)
				{
					StatusWord &= ~STATUSWORD_TARGET_REACHED;
					StatusWord |= STATUSWORD_VELOCITY_ZERO;

					ClrBit(usSRegHoldBuf[PROFILECTRL], PROF_MOTIONEN);
					ControlState = 1;
				}
				else if (ControlState == 1)
				{
					// 开始运动
					SetBit(usSRegHoldBuf[PROFILECTRL], PROF_MOTIONEN);
					ControlState = 2;
				}

				if ((ControlWord6040 & CONTROLWORD_COMMAND_HALT_MASK) == CONTROLWORD_COMMAND_HALT)
				{
					// 停止运动
					ClrBit(usSRegHoldBuf[PROFILECTRL], PROF_MOTIONEN);
					StatusWord |= STATUSWORD_TARGET_REACHED;
					usSRegHoldBuf[WAVECMD] = 0;
					pCiA402Axis->Objects.objTargetVelocity = 0;
					ControlState = 0;
				}

				if (usSRegInBuf[CMDVEL] == usSRegHoldBuf[WAVECMD])
				{
					StatusWord |= STATUSWORD_TARGET_REACHED;
				}
				else
				{
					StatusWord &= ~STATUSWORD_TARGET_REACHED;
				}

				if (usSRegInBuf[CMDVEL] == 0)
				{
					StatusWord |= STATUSWORD_VELOCITY_ZERO;
				}
				else
				{
					StatusWord &= ~STATUSWORD_VELOCITY_ZERO;
				}
			}
			// PROFILE_TORQUE_MODE
			else if (usSRegInBuf[FBOPMODE] == PROFILE_TORQUE_MODE)
			{
				if (ControlState == 0)
				{
					StatusWord &= ~STATUSWORD_TARGET_REACHED;

					ClrBit(usSRegHoldBuf[PROFILECTRL], PROF_MOTIONEN);
					ControlState = 1;
				}
				else if (ControlState == 1)
				{
					// 开始运动
					SetBit(usSRegHoldBuf[PROFILECTRL], PROF_MOTIONEN);
					ControlState = 2;
				}

				if ((ControlWord6040 & CONTROLWORD_COMMAND_HALT_MASK) == CONTROLWORD_COMMAND_HALT)
				{
					// 停止运动
					ClrBit(usSRegHoldBuf[PROFILECTRL], PROF_MOTIONEN);
					StatusWord |= STATUSWORD_TARGET_REACHED;
					usSRegHoldBuf[WAVECMD] = 0;
					pCiA402Axis->Objects.objTargetTorque = 0;
					ControlState = 0;
				}

				if (usSRegInBuf[CMDCUR] == usSRegHoldBuf[WAVECMD])
				{
					StatusWord |= STATUSWORD_TARGET_REACHED;
				}
				else
				{
					StatusWord &= ~STATUSWORD_TARGET_REACHED;
				}
			}
#if ECAT_HOME_ENABLED > 0
			else if (usSRegInBuf[FBOPMODE] == HOMING_MODE)
			{
				if ((ControlWord6040 & CONTROLWORD_COMMAND_STARTHOME_MASK) == CONTROLWORD_COMMAND_STARTHOME)
				{
					if ((ControlWordLatch & CONTROLWORD_COMMAND_STARTHOME_MASK) != CONTROLWORD_COMMAND_STARTHOME) // 开始回零上升沿
					{
						ClrBit(usSRegHoldBuf[DRIVECTRL], CTRL_DOHOME);
						ClrBit(usSRegInBuf[DRIVESTATUS], STATUS_HOMECOMPLETE);
						
						StatusWord &= ~STATUSWORD_TARGET_REACHED;
						StatusWord &= ~STATUSWORD_HOMEATTAINED;
						StatusWord &= ~STATUSWORD_HOMEERROR;
						
						// 更新回零参数
						int16 temp_hm;
						temp_hm = pCiA402Axis->Objects.objHomeMethod;
						if (temp_hm > 128)
							temp_hm -= 256;
						switch (temp_hm)
						{
						case DisengagNLimitToIndex:
						case DisengagPLimitToIndex:
						case DisengagHomeSwitchPToIndex:
						case DisengagHomeSwitchNToIndex:
						case NToIndex:
						case PToIndex:
						case NowPositionAsHome:
						case HardStopNToIndex:
						case HardStopPToIndex:
						case HardStopN:
						case HardStopP:
							usSRegHoldBuf[HOMEMETHOD] = temp_hm; // pCiA402Axis->Objects.objHomeMethod; // 直接赋值结果不对
							break;
						}
						
						usSRegHoldBuf[HOMEOFFSET_H] = pCiA402Axis->Objects.objHomeOffset >> 16;
						usSRegHoldBuf[HOMEOFFSET_L] = pCiA402Axis->Objects.objHomeOffset;
						
						int32 i32FbNum = (((int32)usSRegHoldBuf[FBNUM_H] << 16) + usSRegHoldBuf[FBNUM_L]);
						int16 i16FbDen = usSRegHoldBuf[FBDEN];
						if (i32FbNum <= 0)
							i32FbNum = 1;
						if (i16FbDen <= 0)
							i16FbDen = 1;
					

					// HomeSpeed1 pulse/s->rpm
					int64 i64Temp = pCiA402Axis->Objects.objHomeSpeed.i32HomeSpeedFast;
					if (i64Temp != 0)
					{
						if (GetReg(usSRegHoldBuf[DRIVEMODE], MODE_MOTORTYPE)) // Rotary Motor
						{
							i64Temp = i64Temp * 60;
						}
						i64Temp = i64Temp * i16FbDen / i32FbNum;
						usSRegHoldBuf[HOMESPEED1] = MAX_MIN_LMT(i64Temp, usSRegHoldBuf[MOTORMAXSPEED], 1);
					}
					
					// HomeSpeed2
					i64Temp = pCiA402Axis->Objects.objHomeSpeed.i32HomeSpeedSlow;
					if (i64Temp != 0)
					{
						if (GetReg(usSRegHoldBuf[DRIVEMODE], MODE_MOTORTYPE)) // Rotary Motor
						{
							i64Temp = i64Temp * 60;
						}
						i64Temp = i64Temp * i16FbDen / i32FbNum;
						usSRegHoldBuf[HOMESPEED2] = MAX_MIN_LMT(i64Temp, usSRegHoldBuf[MOTORMAXSPEED], 1);
					}
					
					// HomeAcc
					i64Temp = pCiA402Axis->Objects.objHomeAcceleration;
					if (i64Temp != 0)
					{
						i64Temp = i64Temp * i16FbDen / i32FbNum;
						usSRegHoldBuf[HOMEACC] = MAX_MIN_LMT(i64Temp, 32767, 1);
					}
				}
				else
				{
					// 开始回零
					SetBit(usSRegHoldBuf[DRIVECTRL], CTRL_DOHOME);
					if (GetReg(usSRegInBuf[DRIVESTATUS], STATUS_HOMECOMPLETE))
					{
						StatusWord |= STATUSWORD_TARGET_REACHED;
						StatusWord |= STATUSWORD_HOMEATTAINED;
					}
					else if (mcFaultSource == FaultHomeFailed)
					{
						StatusWord |= STATUSWORD_HOMEERROR;
					}
					else
					{
						StatusWord &= ~STATUSWORD_TARGET_REACHED;
						StatusWord &= ~STATUSWORD_HOMEATTAINED;
						StatusWord &= ~STATUSWORD_HOMEERROR;
					}
				}
			}
			else if ((ControlWord6040 & CONTROLWORD_COMMAND_STARTHOME_MASK) != CONTROLWORD_COMMAND_STARTHOME)
			{
				// 停止回零
				ClrBit(usSRegHoldBuf[DRIVECTRL], CTRL_DOHOME);
				StatusWord |= STATUSWORD_TARGET_REACHED;
			}
			else
			{
				StatusWord |= STATUSWORD_TARGET_REACHED;
				StatusWord |= STATUSWORD_HOMEATTAINED;
			}
		}
#endif // #if ECAT_HOME_ENABLED > 0
			break;
		case STATE_QUICK_STOP_ACTIVE:
			StatusWord |= STATUSWORD_STATE_QUICKSTOPACTIVE;

			if ((pCiA402Axis->Objects.objQuickStopOptionCode != DISABLE_DRIVE) &&
				((pCiA402Axis->Objects.objStatusWord & STATUSWORD_STATE_MASK) != STATUSWORD_STATE_QUICKSTOPACTIVE))
			{
				/*Only execute quick stop action in state transition 11*/
				pCiA402Axis->u16PendingOptionCode = 0x605A;//STATE_TRANSITION (STATE_OPERATION_ENABLED,STATE_QUICK_STOP_ACTIVE);
				return;
			}

			if ((ControlWord6040 & CONTROLWORD_COMMAND_DISABLEVOLTAGE_MASK) == CONTROLWORD_COMMAND_DISABLEVOLTAGE)
			{
				pCiA402Axis->i16State = STATE_SWITCH_ON_DISABLED; // Transition 12
			}

			/*NOTE: it is not recommend to support transition 16 */
			break;
		case STATE_FAULT_REACTION_ACTIVE:
			StatusWord |= (STATUSWORD_STATE_FAULTREACTIONACTIVE);
			if (pCiA402Axis->Objects.objFaultReactionCode != DISABLE_DRIVE)
			{
				/*fault reaction pending*/
				pCiA402Axis->u16PendingOptionCode = 0x605E;
				return;
			}
			
			ClrBit(usSRegHoldBuf[DRIVECTRL], CTRL_CLEARERR);
			// Automatic transition
			pCiA402Axis->i16State = STATE_FAULT;// Transition 14

			//            SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_DISABLE, CTRL_DISABLE);

			break;
		case STATE_FAULT:
			StatusWord |= (STATUSWORD_STATE_FAULT);

			if ((ControlWord6040 & CONTROLWORD_COMMAND_FAULTRESET_MASK) == CONTROLWORD_COMMAND_FAULTRESET)
			{
				pCiA402Axis->i16State = STATE_SWITCH_ON_DISABLED;// Transition 15

				// 有故障则清错
				if (mcFaultSource != FaultNoSource)
				{
					SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_ENABLE, 0);
					SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_CLEARERR, CTRL_CLEARERR);
					CiA402_LocalError_OnceFlag = 0;	//清零一次故障后就可以再次进入故障判断，此处需要一句，状态机切换那里也需要一句
				}
			}
			break;

		default:    //the sate variable is set to in invalid value => rest Axis
			StatusWord = (STATUSWORD_STATE_NOTREADYTOSWITCHON);
			pCiA402Axis->i16State = STATE_NOT_READY_TO_SWITCH_ON;
			break;

		}// switch(current state)
		

		/*Update operational functions (the low level power supply is always TRUE*/
		switch (pCiA402Axis->i16State)
		{
		case STATE_NOT_READY_TO_SWITCH_ON:
		case STATE_SWITCH_ON_DISABLED:
		case STATE_READY_TO_SWITCH_ON:
			pCiA402Axis->bBrakeApplied = TRUE;
			pCiA402Axis->bHighLevelPowerApplied = FALSE;
			pCiA402Axis->bAxisFunctionEnabled = FALSE;
			pCiA402Axis->bConfigurationAllowed = TRUE;
			break;
		case STATE_SWITCHED_ON:
			pCiA402Axis->bBrakeApplied = TRUE;
			pCiA402Axis->bHighLevelPowerApplied = TRUE;
			pCiA402Axis->bAxisFunctionEnabled = FALSE;
			pCiA402Axis->bConfigurationAllowed = TRUE;
			break;
		case STATE_OPERATION_ENABLED:
		case STATE_QUICK_STOP_ACTIVE:
		case STATE_FAULT_REACTION_ACTIVE:
			pCiA402Axis->bBrakeApplied = FALSE;
			pCiA402Axis->bHighLevelPowerApplied = TRUE;
			pCiA402Axis->bAxisFunctionEnabled = TRUE;
			pCiA402Axis->bConfigurationAllowed = FALSE;
			break;
		case STATE_FAULT:
			pCiA402Axis->bBrakeApplied = TRUE;
			pCiA402Axis->bHighLevelPowerApplied = FALSE;
			pCiA402Axis->bAxisFunctionEnabled = FALSE;
			pCiA402Axis->bConfigurationAllowed = TRUE;
			break;
		default:
			pCiA402Axis->bBrakeApplied = TRUE;
			pCiA402Axis->bHighLevelPowerApplied = FALSE;
			pCiA402Axis->bAxisFunctionEnabled = FALSE;
			pCiA402Axis->bConfigurationAllowed = TRUE;
			break;
		}

		if (pCiA402Axis->bHighLevelPowerApplied == TRUE)
			StatusWord |= STATUSWORD_VOLTAGE_ENABLED;
		else
			StatusWord &= ~STATUSWORD_VOLTAGE_ENABLED;

		/*state transition finished set controlword complete bit and update status object 0x6041*/
		pCiA402Axis->Objects.objStatusWord = (StatusWord | STATUSWORD_REMOTE);
		
	}
	ControlWordLatch = ControlWord6040;
}

/////////////////////////////////////////////////////////////////////////////////////////
/**
\param ErrorCode

\brief    CiA402_LocalError
\brief this function is called if an error was detected
*////////////////////////////////////////////////////////////////////////////////////////
void CiA402_LocalError(UINT16 ErrorCode)
{
	UINT16 counter = 0;
	for (counter = 0; counter < MAX_AXES; counter++)
	{
		if (LocalAxes[counter].bAxisIsActive)
		{
			LocalAxes[counter].i16State = STATE_FAULT_REACTION_ACTIVE;
			LocalAxes[counter].Objects.objErrorCode = ErrorCode;
		}
	}
}

/////////////////////////////////////////////////////////////////////////////////////////
/**
\brief    CiA402_DummyMotionControl
\brief this functions provides an simple feedback functionality
*////////////////////////////////////////////////////////////////////////////////////////
void CiA402_DummyMotionControl(TCiA402Axis* pCiA402Axis)
{
	INT16 i16FbDen = 0;
	INT32 i32FbNum = 0;
	int64 i64Temp = 0;

	/*Motion Controller shall only be triggered if application is trigger by DC Sync Signals,
	and a valid mode of operation is set*/

	i32FbNum = (((int32)usSRegHoldBuf[FBNUM_H] << 16) + usSRegHoldBuf[FBNUM_L]);
	i16FbDen = usSRegHoldBuf[FBDEN];
	if (i32FbNum <= 0)
		i32FbNum = 1;
	if (i16FbDen <= 0)
		i16FbDen = 1;

	
	if (pCiA402Axis->bAxisFunctionEnabled && pCiA402Axis->bLowLevelPowerApplied &&
		pCiA402Axis->bHighLevelPowerApplied && !pCiA402Axis->bBrakeApplied)
	{
		//        if((pCiA402Axis->Objects.objSoftwarePositionLimit.i32MaxLimit> pCiA402Axis->Objects.objPositionActualValue
		//            || pCiA402Axis->Objects.objPositionActualValue > pCiA402Axis->Objects.objTargetPosition) &&
		//            (pCiA402Axis->Objects.objSoftwarePositionLimit.i32MinLimit < pCiA402Axis->Objects.objPositionActualValue
		//            || pCiA402Axis->Objects.objPositionActualValue < pCiA402Axis->Objects.objTargetPosition))
		//        {
		//            pCiA402Axis->Objects.objStatusWord &= ~STATUSWORD_INTERNAL_LIMIT;

		switch (pCiA402Axis->Objects.objModesOfOperationDisplay)
		{
			//		case PROFILE_POSITION_MODE:// PP
			//			// velocity pulse/s->rpm
			//			i64Temp = pCiA402Axis->Objects.objProfileVelocity;
			//			if (i64Temp != 0)
			//			{
			//				if (GetReg(usSRegHoldBuf[DRIVEMODE], MODE_MOTORTYPE)) // Rotary Motor
			//					i64Temp = i64Temp * 60;
			//				i64Temp = i64Temp * i16FbDen / i32FbNum;
			//				usSRegHoldBuf[PROFILEMAXVEL] = MAX_MIN_LMT(i64Temp, usSRegHoldBuf[MOTORMAXSPEED], 1);
			//			}
			//
			//			// Acc
			//			i64Temp = pCiA402Axis->Objects.objProfileAcceleration;
			//			if (i64Temp != 0)
			//			{
			//				i64Temp = i64Temp * i16FbDen / i32FbNum;
			//				i64Temp = MAX_MIN_LMT(i64Temp, 2147483647, 1);
			//				usSRegHoldBuf[PROFILEMAXACC_H] = i64Temp >> 16;
			//				usSRegHoldBuf[PROFILEMAXACC_L] = i64Temp;
			//			}
			//			break;


		case PROFILE_VELOCITY_MODE: // PV
		case CYCLIC_SYNC_VELOCITY_MODE:// CSV
			// Target Velocity
			if (usSRegHoldBuf[MOTORMAXSPEED] != 0)
			{
				i64Temp = pCiA402Axis->Objects.objTargetVelocity;
				if (GetReg(usSRegHoldBuf[DRIVEMODE], MODE_MOTORTYPE)) // Rotary Motor
				{
					i64Temp = i64Temp * 60;
				}
				CiA402_TargetVelocity = (i64Temp << 14) * i16FbDen / i32FbNum / usSRegHoldBuf[MOTORMAXSPEED];

				if (pCiA402Axis->Objects.objModesOfOperationDisplay == PROFILE_VELOCITY_MODE)
				{
					usSRegHoldBuf[WAVECMD] = CiA402_TargetVelocity;

					i64Temp = pCiA402Axis->Objects.objProfileAcceleration;
					if (i64Temp != 0)
					{
						if (GetReg(usSRegHoldBuf[DRIVEMODE], MODE_MOTORTYPE)) // Rotary Motor
						{
							i64Temp = i64Temp * 60;
						}
						i64Temp = (i64Temp << 22) * i16FbDen / i32FbNum / usSRegHoldBuf[MOTORMAXSPEED] / VELFILE_FREQUENCY;
						usSRegHoldBuf[WAVEINC] = MAX_MIN_LMT(i64Temp, 65535, 1);
					}
				}
			}
			break;

		case PROFILE_TORQUE_MODE: // PT
		case CYCLIC_SYNC_TORQUE_MODE: // CST
			CiA402_TargetTorque = (int32) pCiA402Axis->Objects.objTargetTorque * (int16)usSRegHoldBuf[RMSCURRENT] / (int16)1000;
			if (pCiA402Axis->Objects.objModesOfOperationDisplay == PROFILE_TORQUE_MODE)
			{
				usSRegHoldBuf[WAVECMD] = CiA402_TargetTorque;
			}
			break;

		default:
			break;
		}
		//        }
		//        else
		//        {
		//            pCiA402Axis->Objects.objStatusWord |= STATUSWORD_INTERNAL_LIMIT;
		//        }
	}

	CiA402_TargetPosition = pCiA402Axis->Objects.objTargetPosition;
	
	/*actual position */
	if (1 == usSRegHoldBuf[FEEDBACKMODE]) // Load-side
		pCiA402Axis->Objects.objPositionActualValue = ((int32)usSRegInBuf[SFBACTPOS_H] << 16) + usSRegInBuf[SFBACTPOS_L];
	else
		pCiA402Axis->Objects.objPositionActualValue = ((int32)usSRegInBuf[ACTPOS_H] << 16) + usSRegInBuf[ACTPOS_L];
		
	/*actual velocity */
	i64Temp = (((int64)(int16)usSRegInBuf[ACTVEL] * usSRegHoldBuf[MOTORMAXSPEED] * i32FbNum) >> 14) / i16FbDen;
	if (GetReg(usSRegHoldBuf[DRIVEMODE], MODE_MOTORTYPE)) // Rotary Motor
	{
		i64Temp = i64Temp / (int16)60;
	}	
	pCiA402Axis->Objects.objVelocityActualValue = i64Temp;
	
	/*actual torque */
	pCiA402Axis->Objects.objTorqueActualValue = (int32)(int16)usSRegInBuf[ACTCUR] * 1000 / (int16)usSRegHoldBuf[RMSCURRENT]; //实际电流(0.1%额定电流)

	/*Accept new mode of operation*/
	pCiA402Axis->Objects.objModesOfOperationDisplay = pCiA402Axis->Objects.objModesOfOperation;
	
#if ECAT_PROBE_ENABLED
	/*Touch probe function*/
	usSRegHoldBuf[PROBECONFIG] = pCiA402Axis->Objects.objProbeFunction;

	/*Touch probe status*/
	pCiA402Axis->Objects.objProbeStatus = usSRegInBuf[PROBESTATUS];

	/*Touch probe 1 position positive value*/
	pCiA402Axis->Objects.objProbe1PositionPositive = ((int32)usSRegInBuf[PROBE1DATA_H] << 16) + usSRegInBuf[PROBE1DATA_L];
	
//		/*Touch probe 2 position positive value*/
//		pCiA402Axis->Objects.objProbe2PositionPositive = ((int32)usSRegInBuf[PROBE2DATA_H] << 16) + usSRegInBuf[PROBE2DATA_L];
	
	/*Digital Inputs*/
	pCiA402Axis->Objects.objDigitalInputs = usSRegInBuf[DIGITALINPUT];
#endif // #if ECAT_PROBE_ENABLED
}

/////////////////////////////////////////////////////////////////////////////////////////
/**
\return TRUE if moving on predefined ramp is finished

\brief    CiA402-TransitionAction
\brief this function shall calculate the desired Axis input values to move on a predefined ramp
\brief if the ramp is finished return TRUE
*////////////////////////////////////////////////////////////////////////////////////////
BOOL CiA402_TransitionAction(INT16 Characteristic, TCiA402Axis* pCiA402Axis)
{
	switch (Characteristic)
	{

	case SLOW_DOWN_RAMP:
#if _WIN32
#pragma message ("Warning: Implement slowdown ramp")
#else
/* TODO: Implement slowdown ramp */
#endif
		return TRUE;
		break;
	case QUICKSTOP_RAMP:
#if _WIN32
#pragma message ("Warning: Implement quick stop ramp ramp")
#else
/* TODO: Implement quick stop ramp ramp */
#endif
		return TRUE;
		break;
	case STOP_ON_CURRENT_LIMIT:
#if _WIN32
#pragma message ("Warning: Implement slowdown on current limit ramp")
#else
/* TODO: Implement slowdown on current limit ramp */
#endif
		return TRUE;
		break;
	case STOP_ON_VOLTAGE_LIMIT:
#if _WIN32
#pragma message ("Warning: Implement slowdown on voltage limit ramp")
#else
/* TODO: Implement slowdown on voltage limit ramp */
#endif
		return TRUE;
		break;
	default:
		break;
	}
	return FALSE;
}

/////////////////////////////////////////////////////////////////////////////////////////
/**
\brief    CiA402-Application
\brief check if a state transition is pending and pass desired ramp-code to CiA402TransitionAction()
\brief if this functions returns true the state transition is finished.
*////////////////////////////////////////////////////////////////////////////////////////
void CiA402_Application(TCiA402Axis* pCiA402Axis)
{
	/*clear "Drive follows the command value" flag if the target values from the master overwritten by the local application*/
	if (pCiA402Axis->Objects.objModesOfOperationDisplay != HOMING_MODE)
	{
		if (pCiA402Axis->u16PendingOptionCode != 0 &&
			(pCiA402Axis->Objects.objModesOfOperationDisplay == CYCLIC_SYNC_POSITION_MODE ||
			pCiA402Axis->Objects.objModesOfOperationDisplay == CYCLIC_SYNC_VELOCITY_MODE))
		{
			pCiA402Axis->Objects.objStatusWord &= ~STATUSWORD_DRIVE_FOLLOWS_COMMAND;
		}
		else
			pCiA402Axis->Objects.objStatusWord |= STATUSWORD_DRIVE_FOLLOWS_COMMAND;
	}

	switch (pCiA402Axis->u16PendingOptionCode)
	{
	case 0x605A:
		/*state transition 11 is pending analyse shutdown option code (0x605A)*/
		{
			UINT16 ramp = pCiA402Axis->Objects.objQuickStopOptionCode;
			/*masked and execute specified quick stop ramp characteristic */
			if (pCiA402Axis->Objects.objQuickStopOptionCode > 4 && pCiA402Axis->Objects.objQuickStopOptionCode < 9)
			{
				if (pCiA402Axis->Objects.objQuickStopOptionCode == 5)
					ramp = 1;
				if (pCiA402Axis->Objects.objQuickStopOptionCode == 6)
					ramp = 2;
				if (pCiA402Axis->Objects.objQuickStopOptionCode == 7)
					ramp = 3;
				if (pCiA402Axis->Objects.objQuickStopOptionCode == 8)
					ramp = 4;
			}

			if (CiA402_TransitionAction(ramp, pCiA402Axis))
			{
				/*quick stop ramp is finished complete state transition*/
				pCiA402Axis->u16PendingOptionCode = 0x0;
				if (pCiA402Axis->Objects.objQuickStopOptionCode > 0 && pCiA402Axis->Objects.objQuickStopOptionCode < 5)
				{
					pCiA402Axis->i16State = STATE_SWITCH_ON_DISABLED;    //continue state transition 12
				}
				else if (pCiA402Axis->Objects.objQuickStopOptionCode > 4 && pCiA402Axis->Objects.objQuickStopOptionCode < 9)
					pCiA402Axis->Objects.objStatusWord |= STATUSWORD_TARGET_REACHED;
			}
		}
		break;
	case 0x605B:
		/*state transition 8 is pending analyse shutdown option code (0x605B)*/
		{
			if (CiA402_TransitionAction(pCiA402Axis->Objects.objShutdownOptionCode, pCiA402Axis))
			{
				/*shutdown ramp is finished complete state transition*/
				pCiA402Axis->u16PendingOptionCode = 0x0;
				pCiA402Axis->i16State = STATE_READY_TO_SWITCH_ON;    //continue state transition 8
			}
		}
		break;
	case 0x605C:
		/*state transition 5 is pending analyse Disable operation option code (0x605C)*/
		{
			if (CiA402_TransitionAction(pCiA402Axis->Objects.objDisableOperationOptionCode, pCiA402Axis))
			{
				/*disable operation ramp is finished complete state transition*/
				pCiA402Axis->u16PendingOptionCode = 0x0;
				pCiA402Axis->i16State = STATE_SWITCHED_ON;    //continue state transition 5
			}
		}
		break;

	case 0x605E:
		/*state transition 14 is pending analyse Fault reaction option code (0x605E)*/
		{
			if (CiA402_TransitionAction(pCiA402Axis->Objects.objFaultReactionCode, pCiA402Axis))
			{
				/*fault reaction ramp is finished complete state transition*/
				pCiA402Axis->u16PendingOptionCode = 0x0;
				pCiA402Axis->i16State = STATE_FAULT;    //continue state transition 14
				ClrBit(usSRegHoldBuf[DRIVECTRL], CTRL_CLEARERR);
			}
		}
		break;
	default:
		//pending transition code is invalid => values from the master are used
		if (pCiA402Axis->Objects.objModesOfOperationDisplay != HOMING_MODE)
		{
			pCiA402Axis->Objects.objStatusWord |= STATUSWORD_DRIVE_FOLLOWS_COMMAND;
		}
		break;
	}


	// by Victor 20230324
	if ((CiA402_LocalError_OnceFlag == 0) && (mcFaultSource != FaultNoSource))
	{
		CiA402_LocalError(mcFaultSource); // 0xFF00 +
		CiA402_LocalError_OnceFlag = 1;
	}
	if (mcFaultSource == FaultNoSource)
	{
		pCiA402Axis->Objects.objErrorCode = 0;
	}


	if (bDcSyncActive
		&& (pCiA402Axis->u32CycleTime != 0)
		&& ((pCiA402Axis->Objects.objSupportedDriveModes >> (pCiA402Axis->Objects.objModesOfOperation - 1)) & 0x1)) //Mode of Operation (0x6060) - 1 specifies the Bit within Supported Drive Modes (0x6502)
	{
		CiA402_DummyMotionControl(pCiA402Axis);
	}

	usSRegInBuf[CANCONTROLWORD] = pCiA402Axis->Objects.objControlWord;
	usSRegInBuf[CANSTATUSWORD] = pCiA402Axis->Objects.objStatusWord;
	
	usSRegInBuf[PCMDFBRAW_H] = pCiA402Axis->Objects.objTargetPosition >> 16;
	usSRegInBuf[PCMDFBRAW_L] = pCiA402Axis->Objects.objTargetPosition;
	
	usSRegInBuf[FBOPMODERAW] = pCiA402Axis->Objects.objModesOfOperation;
}


/////////////////////////////////////////////////////////////////////////////////////////
/**
\param     index                 index of the requested object.
\param     subindex                subindex of the requested object.
\param     dataSize                received data size of the SDO Download
\param     pObjEntry            handle to the dictionary object returned by
OBJ_GetObjectHandle which was called before
\param    pData                    Pointer to the buffer where the written data can be copied from
\param    bCompleteAccess    Indicates if a complete write of all subindices of the
object shall be done or not

\return    result of the write operation (0 (success) or an abort code (ABORTIDX_.... defined in
sdosrv.h))

\brief    This function writes "Configured Modules" Object 0xF030
*////////////////////////////////////////////////////////////////////////////////////////

UINT8 Write0xF030(UINT16 index, UINT8 subindex, UINT32 dataSize, UINT16 MBXMEM * pData, UINT8 bCompleteAccess)
{

	UINT16 i = subindex;
	UINT16 maxSubindex = sConfiguredModuleIdentList.u16SubIndex0;
	OBJCONST TSDOINFOENTRYDESC OBJMEM * pEntry;
#if COMPLETE_ACCESS_SUPPORTED
	/* lastSubindex is used for complete access to make loop over the requested entries
	to be read, we initialize this variable with the requested subindex that only
	one loop will be done for a single access */
	UINT8 lastSubindex = subindex;
#endif

#if COMPLETE_ACCESS_SUPPORTED
	if (bCompleteAccess)
	{
		if (subindex == 0)
		{
			/* we change the subindex 0 */
			maxSubindex = (UINT8) pData[0];
		}

		/* we write until the maximum subindex */
		lastSubindex = (UINT8) maxSubindex;
	}
	else
#endif
		if (subindex > maxSubindex)
			/* the maximum subindex is reached */
			return ABORTIDX_SUBINDEX_NOT_EXISTING;
		else
		{
			/* we check the write access for single accesses here, a complete write access
			is allowed if at least one entry is writable (in this case the values for the
			read only entries shall be ignored) */
			/* we get the corresponding entry description */
			pEntry = &asEntryDesc0xF030[subindex];

			/* check if we have write access (bits 3-5 (PREOP, SAFEOP, OP) of ObjAccess)
			by comparing with the actual state (bits 1-3 (PREOP, SAFEOP, OP) of AL Status) */
			if (((UINT8)((pEntry->ObjAccess & ACCESS_WRITE) >> 2)) < (nAlStatus & STATE_MASK))
			{
				/* we don't have write access */
				if ((pEntry->ObjAccess & ACCESS_WRITE) == 0)
				{
					/* it is a read only entry */
					return ABORTIDX_READ_ONLY_ENTRY;
				}
				else
				{
					/* we don't have write access in this state */
					return ABORTIDX_IN_THIS_STATE_DATA_CANNOT_BE_READ_OR_STORED;
				}
			}
		}

		/* we use the standard write function */
#if COMPLETE_ACCESS_SUPPORTED
		for (i = subindex; i <= lastSubindex; i++)
#endif
		{
			/* we have to copy the entry */
			if (i == 0)
			{
				/*check if the value for subindex0 is valid */
				if (MAX_AXES < (UINT8) pData[0])
				{
					return ABORTIDX_VALUE_TOO_GREAT;
				}

				sConfiguredModuleIdentList.u16SubIndex0 = pData[0];

				/* we increment the destination pointer by 2 because the subindex 0 will be
				transmitted as UINT16 for a complete access */
				pData++;
			}
			else
			{
				UINT32 CurValue = sConfiguredModuleIdentList.aEntries[(i - 1)];
				UINT16 MBXMEM * pVarPtr = (UINT16 MBXMEM *) & sConfiguredModuleIdentList.aEntries[(i - 1)];

#if BIG_ENDIAN_16BIT || BIG_ENDIAN_FORMAT
				pVarPtr[0] = SWAPWORD(pData[1]);
				pVarPtr[1] = SWAPWORD(pData[0]);
#else
				pVarPtr[0] = pData[0];
				pVarPtr[1] = pData[1];
#endif
				pData += 2;

				/*Check if valid value was written*/
				if ((sConfiguredModuleIdentList.aEntries[(i - 1)] != (UINT32) CSV_CSP_MODULE_ID)
					&& (sConfiguredModuleIdentList.aEntries[(i - 1)] != (UINT32) CSP_MODULE_ID)
					&& (sConfiguredModuleIdentList.aEntries[(i - 1)] != (UINT32) CSV_MODULE_ID)
					&& (sConfiguredModuleIdentList.aEntries[(i - 1)] != 0))
				{
					/*write previous value*/
					sConfiguredModuleIdentList.aEntries[(i - 1)] = CurValue;

					/*reset subindex 0 (if required)*/
					if (sConfiguredModuleIdentList.aEntries[(i - 1)] != 0)
					{
						sConfiguredModuleIdentList.u16SubIndex0 = i;
					}
					else
					{
						/*current entry is 0 => set subindex0 value i-1*/
						sConfiguredModuleIdentList.u16SubIndex0 = (i - 1);
					}


					return ABORTIDX_VALUE_EXCEEDED;
				}
			}
		}

		/*Update PDO assign objects and 0xF010 (Module Profile List)*/
		{
			UINT8 cnt = 0;

			/*Update 0xF010.0 */
			sModuleProfileInfo.u16SubIndex0 = sConfiguredModuleIdentList.u16SubIndex0;

			/*Update PDO assign SI0*/
			sRxPDOassign.u16SubIndex0 = sConfiguredModuleIdentList.u16SubIndex0;
			sTxPDOassign.u16SubIndex0 = sConfiguredModuleIdentList.u16SubIndex0;

			for (cnt = 0; cnt < sConfiguredModuleIdentList.u16SubIndex0; cnt++)
			{
				/*all Modules have the same profile number*/
				sModuleProfileInfo.aEntries[cnt] = DEVICE_PROFILE_TYPE;

				switch (sConfiguredModuleIdentList.aEntries[cnt])
				{
				case CSV_CSP_MODULE_ID:
					sRxPDOassign.aEntries[cnt] = (0x1600 + (0x10 *cnt));
					sTxPDOassign.aEntries[cnt] = (0x1A00 + (0x10 *cnt));
					break;
				case CSP_MODULE_ID:
					sRxPDOassign.aEntries[cnt] = (0x1601 + (0x10 *cnt));
					sTxPDOassign.aEntries[cnt] = (0x1A01 + (0x10 *cnt));
					break;
				case CSV_MODULE_ID:
					sRxPDOassign.aEntries[cnt] = (0x1602 + (0x10 *cnt));
					sTxPDOassign.aEntries[cnt] = (0x1A02 + (0x10 *cnt));
					break;
				default:
					sRxPDOassign.aEntries[cnt] = 0;
					sTxPDOassign.aEntries[cnt] = 0;

					sModuleProfileInfo.aEntries[cnt] = 0;
					break;
				}
			}
		}

		return 0;
}

/*-----------------------------------------------------------------------------------------
------
------    generic functions
------
-----------------------------------------------------------------------------------------*/
/////////////////////////////////////////////////////////////////////////////////////////
/**
\brief    The function is called when an error state was acknowledged by the master

*////////////////////////////////////////////////////////////////////////////////////////

void APPL_AckErrorInd(UINT16 stateTrans)
{

}

/////////////////////////////////////////////////////////////////////////////////////////
/**
\return    AL Status Code (see ecatslv.h ALSTATUSCODE_....)

\brief    The function is called in the state transition from INIT to PREOP when
all general settings were checked to start the mailbox handler. This function
informs the application about the state transition, the application can refuse
the state transition when returning an AL Status error code.
The return code NOERROR_INWORK can be used, if the application cannot confirm
the state transition immediately, in that case the application need to be complete
the transition by calling ECAT_StateChange.

*////////////////////////////////////////////////////////////////////////////////////////

UINT16 APPL_StartMailboxHandler(void)
{
	return ALSTATUSCODE_NOERROR;
}

/////////////////////////////////////////////////////////////////////////////////////////
/**
\return     0, NOERROR_INWORK

\brief    The function is called in the state transition from PREEOP to INIT
to stop the mailbox handler. This functions informs the application
about the state transition, the application cannot refuse
the state transition.

*////////////////////////////////////////////////////////////////////////////////////////

UINT16 APPL_StopMailboxHandler(void)
{
	return ALSTATUSCODE_NOERROR;
}

/////////////////////////////////////////////////////////////////////////////////////////
/**
\param    pIntMask    pointer to the AL Event Mask which will be written to the AL event Mask
register (0x204) when this function is succeeded. The event mask can be adapted
in this function
\return    AL Status Code (see ecatslv.h ALSTATUSCODE_....)

\brief    The function is called in the state transition from PREOP to SAFEOP when
all general settings were checked to start the input handler. This function
informs the application about the state transition, the application can refuse
the state transition when returning an AL Status error code.
The return code NOERROR_INWORK can be used, if the application cannot confirm
the state transition immediately, in that case the application need to be complete
the transition by calling ECAT_StateChange.
*////////////////////////////////////////////////////////////////////////////////////////

UINT16 APPL_StartInputHandler(UINT16 * pIntMask)
{
	UINT32 Sync0CycleTime = 0;
	if (sConfiguredModuleIdentList.u16SubIndex0 == 0)
	{
		/* Object 0xF030 was not written before
		 * => update object 0xF010 (Module profile list) and 0xF050 (Detected Module List)*/

		UINT8 cnt = 0;

		/*Update 0xF010.0 */
		sModuleProfileInfo.u16SubIndex0 = sRxPDOassign.u16SubIndex0;

		/*Update 0xF050.0*/
		sDetectedModuleIdentList.u16SubIndex0 = sRxPDOassign.u16SubIndex0;

		for (cnt = 0; cnt < sRxPDOassign.u16SubIndex0; cnt++)
		{
			/*all Modules have the same profile number*/
			sModuleProfileInfo.aEntries[cnt] = DEVICE_PROFILE_TYPE;

			switch ((sRxPDOassign.aEntries[cnt] & 0x000F)) //get only identification of the PDO mapping object
			{
			case 0x0:   //csv/csp PDO selected
				sDetectedModuleIdentList.aEntries[cnt] = CSV_CSP_MODULE_ID;
				break;
			case 0x1:   //csp PDO selected
				sDetectedModuleIdentList.aEntries[cnt] = CSP_MODULE_ID;
				break;
			case 0x2:   //csv PDO selected
				sDetectedModuleIdentList.aEntries[cnt] = CSV_MODULE_ID;
				break;

			}

		}
	}

	HW_EscReadDWord(Sync0CycleTime, ESC_DC_SYNC0_CYCLETIME_OFFSET);
	Sync0CycleTime = SWAPDWORD(Sync0CycleTime);

	/*Init CiA402 structure if the device is in SM Sync mode
	the CiA402 structure will be Initialized after calculation of the Cycle time*/
	if (bDcSyncActive == TRUE)
	{
		UINT16 i;
		Sync0CycleTime = Sync0CycleTime / 1000; //get cycle time in us
		for (i = 0; i < MAX_AXES; i++)
		{
			if (LocalAxes[i].bAxisIsActive)
				LocalAxes[i].u32CycleTime = Sync0CycleTime;
		}
		usSRegInBuf[FBSYNCACT] = LocalAxes[0].u32CycleTime;
	}
#if DIAGNOSIS_SUPPORTED
	else
	{
		/*CiA402 Motion Controller requires DC Synchronisation, Dump diag message is DC is not active*/
		Diag_CreateNewMessage(DIAG_CODE_APPL_SYNC, DIAG_MSG_TYPE_WARNING, 0x20, 0, NULL);
	}
#endif

	return ALSTATUSCODE_NOERROR;
}

/////////////////////////////////////////////////////////////////////////////////////////
/**
\return     0, NOERROR_INWORK

\brief    The function is called in the state transition from SAFEOP to PREEOP
to stop the input handler. This functions informs the application
about the state transition, the application cannot refuse
the state transition.

*////////////////////////////////////////////////////////////////////////////////////////

UINT16 APPL_StopInputHandler(void)
{
	return ALSTATUSCODE_NOERROR;
}

/////////////////////////////////////////////////////////////////////////////////////////
/**
\return    AL Status Code (see ecatslv.h ALSTATUSCODE_....)

\brief    The function is called in the state transition from SAFEOP to OP when
all general settings were checked to start the output handler. This function
informs the application about the state transition, the application can refuse
the state transition when returning an AL Status error code.
The return code NOERROR_INWORK can be used, if the application cannot confirm
the state transition immediately, in that case the application need to be complete
the transition by calling ECAT_StateChange.
*////////////////////////////////////////////////////////////////////////////////////////

UINT16 APPL_StartOutputHandler(void)
{
	return ALSTATUSCODE_NOERROR;
}

/////////////////////////////////////////////////////////////////////////////////////////
/**
\return     0, NOERROR_INWORK

\brief    The function is called in the state transition from OP to SAFEOP
to stop the output handler. This functions informs the application
about the state transition, the application cannot refuse
the state transition.

*////////////////////////////////////////////////////////////////////////////////////////

UINT16 APPL_StopOutputHandler(void)
{
	return ALSTATUSCODE_NOERROR;
}

/////////////////////////////////////////////////////////////////////////////////////////
/**
\return     0(ALSTATUSCODE_NOERROR), NOERROR_INWORK
\param      pInputSize  pointer to save the input process data length
\param      pOutputSize  pointer to save the output process data length

\brief    This function calculates the process data sizes from the actual SM-PDO-Assign
and PDO mapping
*////////////////////////////////////////////////////////////////////////////////////////
UINT16 APPL_GenerateMapping(UINT16 * pInputSize, UINT16 * pOutputSize)
{
	UINT16 result = ALSTATUSCODE_NOERROR;
	UINT16 PDOAssignEntryCnt = 0;
	UINT8 AxisIndex = 0;
	UINT16 u16cnt = 0;
	UINT16 InputSize = 0;
	UINT16 OutputSize = 0;
	TOBJECT OBJMEM * pDiCEntry = NULL;

	if (sRxPDOassign.u16SubIndex0 > MAX_AXES)
		return ALSTATUSCODE_NOVALIDOUTPUTS;

	/*Update object dictionary according to activated axis
	which axes are activated is calculated by object 0x1C12*/
	for (PDOAssignEntryCnt = 0; PDOAssignEntryCnt < sRxPDOassign.u16SubIndex0; PDOAssignEntryCnt++)
	{
		/*The PDO mapping objects are specified with an 0x10 offset => get the axis index*/
		AxisIndex = (sRxPDOassign.aEntries[PDOAssignEntryCnt] & 0xF0) >> 4;

		if (AxisIndex == PDOAssignEntryCnt)
		{
			/*Axis is mapped to process data check if axis objects need to be added to the object dictionary*/

			if (!LocalAxes[PDOAssignEntryCnt].bAxisIsActive)
			{
				/*add objects to dictionary*/
				pDiCEntry = LocalAxes[PDOAssignEntryCnt].ObjDic;

				while (pDiCEntry->Index != 0xFFFF)
				{
					result = COE_AddObjectToDic(pDiCEntry);

					if (result != 0)
					{
						return result;
					}

					pDiCEntry++;    //get next entry
				}


				LocalAxes[PDOAssignEntryCnt].bAxisIsActive = TRUE;
			}

		}
		else
		{
			/*Axis is not mapped to process data check if axis objects need to be removed from object dictionary*/
			if (LocalAxes[PDOAssignEntryCnt].bAxisIsActive)
			{
				/*add objects to dictionary*/
				pDiCEntry = LocalAxes[PDOAssignEntryCnt].ObjDic;

				while (pDiCEntry->Index != 0xFFFF)
				{
					COE_RemoveDicEntry(pDiCEntry->Index);

					pDiCEntry++;    //get next entry
				}


				LocalAxes[PDOAssignEntryCnt].bAxisIsActive = FALSE;
			}
		}

	}

	/*Scan object 0x1C12 RXPDO assign*/
	for (PDOAssignEntryCnt = 0; PDOAssignEntryCnt < sRxPDOassign.u16SubIndex0; PDOAssignEntryCnt++)
	{
		switch ((sRxPDOassign.aEntries[PDOAssignEntryCnt] & 0x000F))    //mask Axis type (supported modes)
		{
		case 0:
			/*drive mode supported    csv(cyclic sync velocity) : bit 8
			csp (cyclic sync position) : bit 7*/
			LocalAxes[PDOAssignEntryCnt].Objects.objSupportedDriveModes = 0x3AD; // csp/csv/cst/hm/pp/pv/pt
			for (u16cnt = 0; u16cnt < LocalAxes[PDOAssignEntryCnt].Objects.sRxPDOMap0.u16SubIndex0; u16cnt++)
			{
				OutputSize += (UINT16)(LocalAxes[PDOAssignEntryCnt].Objects.sRxPDOMap0.aEntries[u16cnt] & 0xFF);
			}
			break;
		case 1:
			/*drive mode supported    csp(cyclic sync position) : bit 7*/
			LocalAxes[PDOAssignEntryCnt].Objects.objSupportedDriveModes = 0xA1; // csp/pp/hm
			for (u16cnt = 0; u16cnt < LocalAxes[PDOAssignEntryCnt].Objects.sRxPDOMap1.u16SubIndex0; u16cnt++)
			{
				OutputSize += (UINT16)(LocalAxes[PDOAssignEntryCnt].Objects.sRxPDOMap1.aEntries[u16cnt] & 0xFF);
			}
			break;
		case 2:
			/*drive mode supported    csv(cyclic sync velocity) : bit 8*/
			LocalAxes[PDOAssignEntryCnt].Objects.objSupportedDriveModes = 0x100;
			for (u16cnt = 0; u16cnt < LocalAxes[PDOAssignEntryCnt].Objects.sRxPDOMap2.u16SubIndex0; u16cnt++)
			{
				OutputSize += (UINT16)(LocalAxes[PDOAssignEntryCnt].Objects.sRxPDOMap2.aEntries[u16cnt] & 0xFF);
			}
			break;
		}
	}

	OutputSize = OutputSize >> 3;

	if (result == 0)
	{
		/*Scan Object 0x1C13 TXPDO assign*/
		for (PDOAssignEntryCnt = 0; PDOAssignEntryCnt < sTxPDOassign.u16SubIndex0; PDOAssignEntryCnt++)
		{
			switch ((sTxPDOassign.aEntries[PDOAssignEntryCnt] & 0x000F))    //mask Axis type (supported modes)
			{
			case 0: /*csp/csv/cst*/
				for (u16cnt = 0; u16cnt < LocalAxes[PDOAssignEntryCnt].Objects.sTxPDOMap0.u16SubIndex0; u16cnt++)
				{
					InputSize += (UINT16)(LocalAxes[PDOAssignEntryCnt].Objects.sTxPDOMap0.aEntries[u16cnt] & 0xFF);
				}
				break;
			case 1: /*csp*/
				for (u16cnt = 0; u16cnt < LocalAxes[PDOAssignEntryCnt].Objects.sTxPDOMap1.u16SubIndex0; u16cnt++)
				{
					InputSize += (UINT16)(LocalAxes[PDOAssignEntryCnt].Objects.sTxPDOMap1.aEntries[u16cnt] & 0xFF);
				}
				break;
			case 2: /*csv*/
				for (u16cnt = 0; u16cnt < LocalAxes[PDOAssignEntryCnt].Objects.sTxPDOMap2.u16SubIndex0; u16cnt++)
				{
					InputSize += (UINT16)(LocalAxes[PDOAssignEntryCnt].Objects.sTxPDOMap2.aEntries[u16cnt] & 0xFF);
				}
				break;
			}
		}

		InputSize = InputSize >> 3;
	}

	*pInputSize = InputSize;
	*pOutputSize = OutputSize;
	return result;
}

/////////////////////////////////////////////////////////////////////////////////////////
/**
\param      pData  pointer to input process data
\brief      This function will copies the inputs from the local memory to the ESC memory
to the hardware
*////////////////////////////////////////////////////////////////////////////////////////
void APPL_InputMapping(UINT16 * pData)
{
	UINT16 j = 0;
	//    UINT8 *pTmpData = (UINT8 *)pData;
#if ECAT_SPI_DMA_ISR_ENABLED > 0
	UINT16 * pTmpData = (UINT16 *) pData + 1;
#else
	UINT16 * pTmpData = (UINT16 *) pData;
#endif
	
	UINT8 AxisIndex;

	for (j = 0; j < sTxPDOassign.u16SubIndex0; j++)
	{
		/*The Axis index is based on the PDO mapping offset (0x10)*/
		AxisIndex = ((sTxPDOassign.aEntries[j] & 0xF0) >> 4);

		switch ((sTxPDOassign.aEntries[j] & 0x000F))
		{
		case 0:    //copy csp/csv/cst TxPDO entries
			{
				*pTmpData++ = LocalAxes[AxisIndex].Objects.objStatusWord;

				*pTmpData = LocalAxes[AxisIndex].Objects.objModesOfOperationDisplay & 0xFF;
				pTmpData = (UINT16 *)((UINT8 *) pTmpData + 1);

				*pTmpData++ = LocalAxes[AxisIndex].Objects.objErrorCode;

				*pTmpData++ = LocalAxes[AxisIndex].Objects.objPositionActualValue & 0xFFFF;
				*pTmpData++ = LocalAxes[AxisIndex].Objects.objPositionActualValue >> 16;

				*pTmpData++ = LocalAxes[AxisIndex].Objects.objVelocityActualValue & 0xFFFF;
				*pTmpData++ = LocalAxes[AxisIndex].Objects.objVelocityActualValue >> 16;
				
				*pTmpData++ = LocalAxes[AxisIndex].Objects.objTorqueActualValue;
			}
			break;
		case 1://copy csp TxPDO entries
			{
				*pTmpData++ = LocalAxes[AxisIndex].Objects.objStatusWord;
				
				*pTmpData++ = LocalAxes[AxisIndex].Objects.objErrorCode;

				*pTmpData++ = LocalAxes[AxisIndex].Objects.objPositionActualValue & 0xFFFF;
				*pTmpData++ = LocalAxes[AxisIndex].Objects.objPositionActualValue >> 16;
				
#if ECAT_PROBE_ENABLED
				*pTmpData++ = LocalAxes[AxisIndex].Objects.objProbeStatus;

				*pTmpData++ = LocalAxes[AxisIndex].Objects.objProbe1PositionPositive & 0xFFFF;
				*pTmpData++ = LocalAxes[AxisIndex].Objects.objProbe1PositionPositive >> 16;
				
				*pTmpData++ = LocalAxes[AxisIndex].Objects.objDigitalInputs & 0xFFFF;
				*pTmpData++ = LocalAxes[AxisIndex].Objects.objDigitalInputs >> 16;
#endif // #if ECAT_PROBE_ENABLED
			}
			break;
		case 2://copy csv TxPDO entries
			{

				*pTmpData++ = LocalAxes[AxisIndex].Objects.objStatusWord;

				*pTmpData++ = LocalAxes[AxisIndex].Objects.objPositionActualValue & 0xFFFF;
				*pTmpData++ = LocalAxes[AxisIndex].Objects.objPositionActualValue >> 16;

			}
			break;
		}    //switch TXPDO entry
	}
}

/////////////////////////////////////////////////////////////////////////////////////////
/**
\param      pData  pointer to output process data

\brief    This function will copies the outputs from the ESC memory to the local memory
to the hardware
*////////////////////////////////////////////////////////////////////////////////////////
void APPL_OutputMapping(UINT16 * pData)
{
	UINT16 j = 0;
	UINT8 AxisIndex;
//	UINT16 *pTmpData = pData;
#if ECAT_SPI_DMA_ISR_ENABLED > 0
#if ECAT_SPI_READNOWAIT_ENABLED > 0
#if ECAT_SPI_DMA_BUGFIX_ENABLED > 0
	UINT16 * pTmpData = (UINT16 *)((UINT8 *) pData + 3);
#else
	UINT16 * pTmpData = (UINT16 *)((UINT8 *) pData + 2);
#endif
#else
#if ECAT_SPI_DMA_BUGFIX_ENABLED > 0
	UINT16 * pTmpData = (UINT16 *)((UINT8 *) pData + 4);
#else
	UINT16 * pTmpData = (UINT16 *)((UINT8 *) pData + 3);
#endif
#endif
#else
	UINT16 * pTmpData = (UINT16 *) pData;
#endif

	for (j = 0; j < sRxPDOassign.u16SubIndex0; j++)
	{
		/*The Axis index is based on the PDO mapping offset (0x10)*/
		AxisIndex = ((sRxPDOassign.aEntries[j] & 0xF0) >> 4);

		switch ((sRxPDOassign.aEntries[j] & 0x000F))
		{
		case 0:    //csp/csv/cst RxPDO    entries
			{
				LocalAxes[AxisIndex].Objects.objControlWord = SWAPWORD(*pTmpData++);

				LocalAxes[AxisIndex].Objects.objModesOfOperation = SWAPWORD(*pTmpData) & 0xff;
				pTmpData = (UINT16 *)((UINT8 *) pTmpData + 1);

				LocalAxes[AxisIndex].Objects.objTargetPosition = SWAPWORD(*pTmpData++);
				LocalAxes[AxisIndex].Objects.objTargetPosition += (SWAPWORD(*pTmpData++) << 16);
				
				LocalAxes[AxisIndex].Objects.objTargetVelocity = SWAPWORD(*pTmpData++);
				LocalAxes[AxisIndex].Objects.objTargetVelocity += (SWAPWORD(*pTmpData++) << 16);
				
				LocalAxes[AxisIndex].Objects.objTargetTorque = SWAPWORD(*pTmpData++);
			}

			break;
		case 1:    //csp RxPDO    entries
			{
				LocalAxes[AxisIndex].Objects.objControlWord = SWAPWORD(*pTmpData++);

				LocalAxes[AxisIndex].Objects.objTargetPosition = SWAPWORD(*pTmpData++);
				LocalAxes[AxisIndex].Objects.objTargetPosition += (SWAPWORD(*pTmpData++) << 16);
#if ECAT_PROBE_ENABLED
				LocalAxes[AxisIndex].Objects.objProbeFunction = SWAPWORD(*pTmpData++);
#endif // #if ECAT_PROBE_ENABLED
			}
			break;
		case 2:    //csv RxPDO    entries
			{
				LocalAxes[AxisIndex].Objects.objControlWord = SWAPWORD(*pTmpData++);

				LocalAxes[AxisIndex].Objects.objTargetPosition = SWAPWORD(*pTmpData++);
				LocalAxes[AxisIndex].Objects.objTargetPosition += (SWAPWORD(*pTmpData++) << 16);

			}
			break;
		}
	}
}
/////////////////////////////////////////////////////////////////////////////////////////
/**
\brief    This function will called from the synchronisation ISR
or from the mainloop if no synchronisation is supported
*////////////////////////////////////////////////////////////////////////////////////////
void APPL_Application(void)
{
	UINT16 i;

	for (i = 0; i < MAX_AXES; i++)
	{
		if (LocalAxes[i].bAxisIsActive)
			CiA402_Application(&LocalAxes[i]);
	}
}

#if EXPLICIT_DEVICE_ID
/////////////////////////////////////////////////////////////////////////////////////////
/**
\return    The Explicit Device ID of the EtherCAT slave

\brief     Calculate the Explicit Device ID
*////////////////////////////////////////////////////////////////////////////////////////
UINT16 APPL_GetDeviceID(void)
{
	return 0x0005;
}
#endif

#if USE_DEFAULT_MAIN
/////////////////////////////////////////////////////////////////////////////////////////
/**

\brief    This is the main function

*////////////////////////////////////////////////////////////////////////////////////////
/*=================================================================================
Function Name	:	EcatOpModeSW_Update(void)
Description		:	管理EtherCAT的Modes of operation切换
Parameter		:	None.
Author			:	Summer Li
Date			:	2025-4-21
=================================================================================*/
void EcatOpModeSW_Update(void)
{
	if (mcRegParam.WorkMode == COMM_ECAT)
	{
		if ((mcState == mcRun || mcState == mcHome) && (mcFaultSource == FaultNoSource))
		{
			if (usSRegInBuf[FBOPMODE] != usSRegInBuf[FBOPMODERAW])
			{
				if (usSRegInBuf[FBOPMODE] == CYCLIC_SYNC_POSITION_MODE && (usSRegInBuf[FBOPMODERAW] == HOMING_MODE ||
					usSRegInBuf[FBOPMODERAW] == PROFILE_POSITION_MODE))
				{
					Motor_Profile_Reset();	// 初始化轨迹规划相关变量
				}
				else if (usSRegInBuf[FBOPMODE] != CYCLIC_SYNC_POSITION_MODE && usSRegInBuf[FBOPMODERAW] == CYCLIC_SYNC_POSITION_MODE)
				{
					mcFocCtrl.TargetRefFirstFlag = 0; // 计算位置命令的标志位清零
					ECATCSP_Reset();	
				}

				usSRegInBuf[FBOPMODE] = usSRegInBuf[FBOPMODERAW];
				RunMode_Update();
			}
		}
		else
		{
			usSRegInBuf[FBOPMODE] = usSRegInBuf[FBOPMODERAW];
		}
	}
	else
	{
		usSRegInBuf[FBOPMODE] = NO_MODE;
	}
}


/*=================================================================================
Function Name	:	EcatInit(void)
Description		:	EtherCAT通讯初始化
Parameter		:	None.
Author			:	Victor Jin
Date			:	2022-11-22
=================================================================================*/
void EcatInit(void)
{
	/* initialize the Hardware and the EtherCAT Slave Controller */
	if (HW_Init())
	{	
		Fault_Handler(FaultECatTimeOut, FLAG_ECAT);
		return;
	}
	else
	{
		Fault_Handler(FaultNoSource, FLAG_ECAT);
	}
	

	MainInit();

	/*Initialize Axes structures*/
	CiA402_Init();

	/*Create basic mapping*/
	APPL_GenerateMapping(&nPdInputSize, &nPdOutputSize);

	bRunApplication = TRUE;
}


/*=================================================================================
Function Name	:	EcatHandle(void)
Description		:	EtherCAT应用主循环
Parameter		:	None.
Author			:	Victor Jin
Date			:	2022-11-22
=================================================================================*/
void EcatHandle(void)
{
	if (mcRegParam.WorkMode == COMM_ECAT)
	{
		if (bRunApplication == TRUE) // 初始化成功
		{
			MainLoop();
			usSRegInBuf[ECCOMMSTATE] = nAlStatus;
		}
		else
		{
			if(mcFaultSource != FaultECatTimeOut && mcWarnSource != FaultECatTimeOut)
				EcatInit(); // 再做一次初始化试试
		}
	}
	else
	{
		usSRegInBuf[ECCOMMSTATE] = 0xFFFF;
	}
}



#endif //#if USE_DEFAULT_MAIN
#endif //#if CiA402_DEVICE

/** @} */

