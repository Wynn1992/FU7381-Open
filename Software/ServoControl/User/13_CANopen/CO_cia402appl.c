/**
\addtogroup CiA402appl CiA402 Sample Application
@{
*/

/**
\file CO_cia402appl.c
\author summer.li@fortiortech.com
\brief Implementation
This file contains all ciA402 specific functions
*/

/*-----------------------------------------------------------------------------------------
------
------    Includes
------
-----------------------------------------------------------------------------------------*/
#include "stdio.h"
#include "CO_cia402appl.h"
#include <Myproject.h>

#if CO_CiA402_DEVICE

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
CO_CiA402Axis LocalCOAxes[MAX_COAXES];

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
void CO_CiA402_Init(void)
{
	CO_CiA402Axis* pCiA402Axis = &LocalCOAxes[0];
	uint16_t counter = 0;
	for (counter = 0; counter < MAX_COAXES; counter++)
	{
		pCiA402Axis = &LocalCOAxes[counter];

		/*Reset Axis buffer*/
		memset(pCiA402Axis, 0, sizeof(CO_CiA402Axis));

		pCiA402Axis->bAxisIsActive = FALSE;
		pCiA402Axis->bBrakeApplied = TRUE;
		pCiA402Axis->bLowLevelPowerApplied = TRUE;
		pCiA402Axis->bHighLevelPowerApplied = FALSE;
		pCiA402Axis->bAxisFunctionEnabled = FALSE;
		pCiA402Axis->bConfigurationAllowed = TRUE;

		pCiA402Axis->i16State = STATE_NOT_READY_TO_SWITCH_ON;
		pCiA402Axis->u16PendingOptionCode = 0x00;
	}
}

/////////////////////////////////////////////////////////////////////////////////////////
/**
\brief    CO_CiA402-Statemachine
This function handles the state machine for devices using the CiA402 profile.
called cyclic from MainLoop()
All described transition numbers are referring to the document
"ETG Implementation Guideline for the CiA402 Axis Profile" located on the EtherCAT.org download section

*////////////////////////////////////////////////////////////////////////////////////////

void CO_CiA402_StateMachine(CO_t* co, OD_RAM_t* od_ram)
{
	CO_NMT_internalState_t NMTstate = CO_NMT_getInternalState(co->NMT);
	bool_t NMTisPreOrOperational = ((NMTstate == CO_NMT_PRE_OPERATIONAL) || (NMTstate == CO_NMT_OPERATIONAL));
	
	if (!NMTisPreOrOperational)
		return;
	
	CO_CiA402Axis* pCiA402Axis = &LocalCOAxes[0];
	uint16_t StatusWord = 0;
	uint16_t ControlWord = 0;
	static uint16_t ControlWordLatch = 0, ControlState = 0;
	uint16_t counter = 0;

	bool_t NMTisOperational = (NMTstate == CO_NMT_OPERATIONAL);

	for (counter = 0; counter < MAX_COAXES; counter++)
	{
		pCiA402Axis = &LocalCOAxes[counter];
		StatusWord = od_ram->x6041_statusword;
		ControlWord = od_ram->x6040_controlword;

		/*clear statusword state and controlword processed complete bits*/
		StatusWord &= ~(STATUSWORD_STATE_MASK | STATUSWORD_REMOTE);

		/*skip state state transition if the previous transition is pending*/
		if (pCiA402Axis->u16PendingOptionCode != 0x0)
		{
			return;
		}
		/*skip transition 1 and 2*/
		if (pCiA402Axis->i16State < STATE_READY_TO_SWITCH_ON && NMTisOperational)
			pCiA402Axis->i16State = STATE_READY_TO_SWITCH_ON;
		
		switch (pCiA402Axis->i16State)
		{
		case STATE_NOT_READY_TO_SWITCH_ON:
			StatusWord |= (STATUSWORD_STATE_NOTREADYTOSWITCHON);
			if (NMTisOperational)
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
			if ((ControlWord & CONTROLWORD_COMMAND_SHUTDOWN_MASK) == CONTROLWORD_COMMAND_SHUTDOWN)
			{
				pCiA402Axis->i16State = STATE_READY_TO_SWITCH_ON; // Transition 2
			}
			break;
		case STATE_READY_TO_SWITCH_ON:
			StatusWord |= (STATUSWORD_STATE_READYTOSWITCHON);
			if (((ControlWord & CONTROLWORD_COMMAND_QUICKSTOP_MASK) == CONTROLWORD_COMMAND_QUICKSTOP)
				|| ((ControlWord & CONTROLWORD_COMMAND_DISABLEVOLTAGE_MASK) == CONTROLWORD_COMMAND_DISABLEVOLTAGE))
			{
				pCiA402Axis->i16State = STATE_SWITCH_ON_DISABLED; // Transition 7
			}
			else if (((ControlWord & CONTROLWORD_COMMAND_SWITCHON_MASK) == CONTROLWORD_COMMAND_SWITCHON) ||
				((ControlWord & CONTROLWORD_COMMAND_SWITCHON_ENABLEOPERATION_MASK) == CONTROLWORD_COMMAND_SWITCHON_ENABLEOPERATION))
			{
				pCiA402Axis->i16State = STATE_SWITCHED_ON;           // Transition 3
			}
			break;
		case STATE_SWITCHED_ON:
			StatusWord |= (STATUSWORD_STATE_SWITCHEDON);

			if ((ControlWord & CONTROLWORD_COMMAND_SHUTDOWN_MASK) == CONTROLWORD_COMMAND_SHUTDOWN)
			{
				pCiA402Axis->i16State = STATE_READY_TO_SWITCH_ON; // Transition 6

			}
			else if (((ControlWord & CONTROLWORD_COMMAND_QUICKSTOP_MASK) == CONTROLWORD_COMMAND_QUICKSTOP
				|| (ControlWord & CONTROLWORD_COMMAND_DISABLEVOLTAGE_MASK) == CONTROLWORD_COMMAND_DISABLEVOLTAGE))
			{
				pCiA402Axis->i16State = STATE_SWITCH_ON_DISABLED; // Transition 10

			}
			else if ((ControlWord & CONTROLWORD_COMMAND_ENABLEOPERATION_MASK) == CONTROLWORD_COMMAND_ENABLEOPERATION)
			{
				pCiA402Axis->i16State = STATE_OPERATION_ENABLED;  // Transition 4
				//The Axis function shall be enabled and all internal set-points cleared.

				// 伺服使能
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_CLEARERR, 0);
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_DISABLE, 0);
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_ENABLE, CTRL_ENABLE);
				ControlState = 0;
			}
			break;
		case STATE_OPERATION_ENABLED:
			StatusWord |= (STATUSWORD_STATE_OPERATIONENABLED);

			if ((ControlWord & CONTROLWORD_COMMAND_DISABLEOPERATION_MASK) == CONTROLWORD_COMMAND_DISABLEOPERATION)
			{
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_DISABLE, CTRL_DISABLE);
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_ENABLE, 0);

//				if (pCiA402Axis->Objects.objDisableOperationOptionCode != DISABLE_DRIVE)
//				{
//					/*disable operation pending*/
//					pCiA402Axis->u16PendingOptionCode = 0x605C; //STATE_TRANSITION (STATE_OPERATION_ENABLED,STATE_SWITCHED_ON);
//					return;
//				}
				pCiA402Axis->i16State = STATE_SWITCHED_ON;				// Transition 5
			}
			else if ((ControlWord & CONTROLWORD_COMMAND_QUICKSTOP_MASK) == CONTROLWORD_COMMAND_QUICKSTOP)
			{
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_DISABLE, CTRL_DISABLE);
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_ENABLE, 0);

				pCiA402Axis->i16State = STATE_QUICK_STOP_ACTIVE;		// Transition 11
			}
			else if ((ControlWord & CONTROLWORD_COMMAND_SHUTDOWN_MASK) == CONTROLWORD_COMMAND_SHUTDOWN)
			{
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_DISABLE, CTRL_DISABLE);
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_ENABLE, 0);

//				if (pCiA402Axis->Objects.objShutdownOptionCode != DISABLE_DRIVE)
//				{
//					/*shutdown operation required*/
//					pCiA402Axis->u16PendingOptionCode = 0x605B;			//STATE_TRANSITION (STATE_OPERATION_ENABLED,STATE_READY_TO_SWITCH_ON);
//					return;
//				}

				pCiA402Axis->i16State = STATE_READY_TO_SWITCH_ON;		// Transition 8
			}
			else if ((ControlWord & CONTROLWORD_COMMAND_DISABLEVOLTAGE_MASK) == CONTROLWORD_COMMAND_DISABLEVOLTAGE)
			{
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_DISABLE, CTRL_DISABLE);
				SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_ENABLE, 0);

				pCiA402Axis->i16State = STATE_SWITCH_ON_DISABLED;		// Transition 9
			}
			// PROFILE_POSITION_MODE
			else if (usSRegInBuf[FBOPMODE] == PROFILE_POSITION_MODE)
			{
				if(((ControlWord & CONTROLWORD_COMMAND_STARTMOVE_MASK) == CONTROLWORD_COMMAND_STARTMOVE) && // 开始运动上升沿
					((ControlWordLatch & CONTROLWORD_COMMAND_STARTMOVE_MASK) != CONTROLWORD_COMMAND_STARTMOVE))
				{
					StatusWord &= ~STATUSWORD_TARGET_REACHED;
					StatusWord &= ~STATUSWORD_FOLLOWINGERROR;
					StatusWord |= STATUSWORD_TARGETPOS_ACK;

					// 更新运动参数
					usSRegHoldBuf[PROFILEMOVDIS_H] = od_ram->x607A_targetPosition >> 16;
					usSRegHoldBuf[PROFILEMOVDIS_L] = od_ram->x607A_targetPosition;

					int32 i32FbNum = (((int32)usSRegHoldBuf[FBNUM_H] << 16) + usSRegHoldBuf[FBNUM_L]);
					int16 i16FbDen = usSRegHoldBuf[FBDEN];
					if (i32FbNum <= 0)
						i32FbNum = 1;
					if (i16FbDen <= 0)
						i16FbDen = 1;


					// velocity pulse/s->rpm
					int64 i64Temp = od_ram->x6081_profileVelocity;
					if (i64Temp != 0) 
					{
						if (GetReg(usSRegHoldBuf[DRIVEMODE], MODE_MOTORTYPE)) // Rotary Motor
							i64Temp = i64Temp * 60;
						i64Temp = i64Temp * i16FbDen / i32FbNum;
						usSRegHoldBuf[PROFILEMAXVEL] = MAX_MIN_LMT(i64Temp, usSRegHoldBuf[MOTORMAXSPEED], 1);
					}
					
					// Acc
					i64Temp = od_ram->x6083_profileAcceleration;
					if (i64Temp != 0)
					{
						i64Temp = i64Temp * i16FbDen / i32FbNum;
						i64Temp = MAX_MIN_LMT(i64Temp, 2147483647, 1);
						usSRegHoldBuf[PROFILEMAXACC_H] = i64Temp >> 16;
						usSRegHoldBuf[PROFILEMAXACC_L] = i64Temp;
					}
					
					
					// 相对/绝对运动
					if ((ControlWord & CONTROLWORD_COMMAND_REL_POS_MASK) == CONTROLWORD_COMMAND_REL_POS) 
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
				else if (((ControlWord & CONTROLWORD_COMMAND_STARTMOVE_MASK) == CONTROLWORD_COMMAND_STARTMOVE) &&
					ControlState == 1 && !GetReg(usSRegInBuf[DRIVESTATUS], STATUS_STOPPED))
				{
					// 开始运动
					ClrBit(usSRegHoldBuf[PROFILECTRL], PROF_MOTIONEN);
					ControlState = 2;
				}
				else if (((ControlWord & CONTROLWORD_COMMAND_STARTMOVE_MASK) == CONTROLWORD_COMMAND_STARTMOVE) &&
					ControlState == 2 && !GetReg(usSRegInBuf[DRIVESTATUS], STATUS_STOPPED))
				{
					// 开始运动
					SetBit(usSRegHoldBuf[PROFILECTRL], PROF_MOTIONEN);
					ControlState = 3;
				}
				
				if ((ControlWord & CONTROLWORD_COMMAND_HALT_MASK) == CONTROLWORD_COMMAND_HALT)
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

				if ((ControlWord & CONTROLWORD_COMMAND_HALT_MASK) == CONTROLWORD_COMMAND_HALT)
				{
					// 停止运动
					ClrBit(usSRegHoldBuf[PROFILECTRL], PROF_MOTIONEN);
					StatusWord |= STATUSWORD_TARGET_REACHED;
					usSRegHoldBuf[WAVECMD] = 0;
					od_ram->x60FF_targetVelocity = 0;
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

				if ((ControlWord & CONTROLWORD_COMMAND_HALT_MASK) == CONTROLWORD_COMMAND_HALT)
				{
					// 停止运动
					ClrBit(usSRegHoldBuf[PROFILECTRL], PROF_MOTIONEN);
					StatusWord |= STATUSWORD_TARGET_REACHED;
					usSRegHoldBuf[WAVECMD] = 0;
					od_ram->x6071_targetTorque = 0;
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
				if ((ControlWord & CONTROLWORD_COMMAND_STARTHOME_MASK) == CONTROLWORD_COMMAND_STARTHOME)
				{
					if((ControlWordLatch & CONTROLWORD_COMMAND_STARTHOME_MASK) != CONTROLWORD_COMMAND_STARTHOME) // 开始回零上升沿
					{
						ClrBit(usSRegHoldBuf[DRIVECTRL], CTRL_DOHOME);
						ClrBit(usSRegInBuf[DRIVESTATUS], STATUS_HOMECOMPLETE);
						
						StatusWord &= ~STATUSWORD_TARGET_REACHED;
						StatusWord &= ~STATUSWORD_HOMEATTAINED;
						StatusWord &= ~STATUSWORD_HOMEERROR;
						
						// 更新回零参数
						int16 temp_hm;
						temp_hm = od_ram->x6098_homingMethod;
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
							usSRegHoldBuf[HOMEMETHOD] = temp_hm; // od_ram->x6098_homingMethod; // 直接赋值结果不对
							break;
						}
						
						usSRegHoldBuf[HOMEOFFSET_H] = od_ram->x607C_homeOffset >> 16;
						usSRegHoldBuf[HOMEOFFSET_L] = od_ram->x607C_homeOffset;
						
						int32 i32FbNum = (((int32)usSRegHoldBuf[FBNUM_H] << 16) + usSRegHoldBuf[FBNUM_L]);
						int16 i16FbDen = usSRegHoldBuf[FBDEN];
						if (i32FbNum <= 0)
							i32FbNum = 1;
						if (i16FbDen <= 0)
							i16FbDen = 1;
						

						// HomeSpeed1 pulse/s->rpm
						int64 i64Temp = od_ram->x6099_homingSpeeds.speedForSwitchSearch;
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
						i64Temp = od_ram->x6099_homingSpeeds.speedForZeroSearch;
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
						i64Temp = od_ram->x609A_homingAcceleration;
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
				else if ((ControlWord & CONTROLWORD_COMMAND_STARTHOME_MASK) != CONTROLWORD_COMMAND_STARTHOME)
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

//			if ((pCiA402Axis->Objects.objQuickStopOptionCode != DISABLE_DRIVE) &&
//				((pCiA402Axis->Objects.objStatusWord & STATUSWORD_STATE_MASK) != STATUSWORD_STATE_QUICKSTOPACTIVE))
//			{
//				/*Only execute quick stop action in state transition 11*/
//				pCiA402Axis->u16PendingOptionCode = 0x605A;//STATE_TRANSITION (STATE_OPERATION_ENABLED,STATE_QUICK_STOP_ACTIVE);
//				return;
//			}

			if ((ControlWord & CONTROLWORD_COMMAND_DISABLEVOLTAGE_MASK) == CONTROLWORD_COMMAND_DISABLEVOLTAGE)
			{
				pCiA402Axis->i16State = STATE_SWITCH_ON_DISABLED; // Transition 12
			}

			/*NOTE: it is not recommend to support transition 16 */
			break;
		case STATE_FAULT_REACTION_ACTIVE:
			StatusWord |= (STATUSWORD_STATE_FAULTREACTIONACTIVE);
//			if (pCiA402Axis->Objects.objFaultReactionCode != DISABLE_DRIVE)
//			{
//				/*fault reaction pending*/
//				pCiA402Axis->u16PendingOptionCode = 0x605E;
//				return;
//			}
			
			ClrBit(usSRegHoldBuf[DRIVECTRL], CTRL_CLEARERR);
			// Automatic transition
			pCiA402Axis->i16State = STATE_FAULT;// Transition 14

			//            SetReg(usSRegHoldBuf[DRIVECTRL], CTRL_DISABLE, CTRL_DISABLE);

			break;
		case STATE_FAULT:
			StatusWord |= (STATUSWORD_STATE_FAULT);

			if ((ControlWord & CONTROLWORD_COMMAND_FAULTRESET_MASK) == CONTROLWORD_COMMAND_FAULTRESET)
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
		od_ram->x6041_statusword = (StatusWord | STATUSWORD_REMOTE);
	}
	
	ControlWordLatch = ControlWord;

}


/////////////////////////////////////////////////////////////////////////////////////////
/**
\brief    CO_CiA402_DummyMotionControl
\brief this functions provides an simple feedback functionality
*////////////////////////////////////////////////////////////////////////////////////////
void CO_CiA402_DummyMotionControl(OD_RAM_t* od_ram)
{
	INT16 i16FbDen = 0;
	INT32 i32FbNum = 0;
	int64 i64Temp = 0;
	CO_CiA402Axis* pCiA402Axis = &LocalCOAxes[0];

	/*Motion Controller shall only be triggered if application is trigger by DC Sync Signals,
	and a valid mode of operation is set*/

	i32FbNum = (((int32)usSRegHoldBuf[FBNUM_H] << 16) + usSRegHoldBuf[FBNUM_L]);
	i16FbDen = usSRegHoldBuf[FBDEN];
	if (i32FbNum <= 0)
		i32FbNum = 1;
	if (i16FbDen <= 0)
		i16FbDen = 1;

    if(pCiA402Axis->bAxisFunctionEnabled && pCiA402Axis->bLowLevelPowerApplied &&
    	pCiA402Axis->bHighLevelPowerApplied && !pCiA402Axis->bBrakeApplied)
	{
		//        if((pCiA402Axis->Objects.objSoftwarePositionLimit.i32MaxLimit> pCiA402Axis->Objects.objPositionActualValue
		//            || pCiA402Axis->Objects.objPositionActualValue > pCiA402Axis->Objects.objTargetPosition) &&
		//            (pCiA402Axis->Objects.objSoftwarePositionLimit.i32MinLimit < pCiA402Axis->Objects.objPositionActualValue
		//            || pCiA402Axis->Objects.objPositionActualValue < pCiA402Axis->Objects.objTargetPosition))
		//        {
		//            pCiA402Axis->Objects.objStatusWord &= ~STATUSWORD_INTERNAL_LIMIT;

		switch (od_ram->x6061_modesOfOperationDisplay)
		{
//		case PROFILE_POSITION_MODE:// PP
//			// velocity pulse/s->rpm
//			i64Temp = od_ram->x6081_profileVelocity;
//			if (i64Temp != 0)
//			{
//				if (GetReg(usSRegHoldBuf[DRIVEMODE], MODE_MOTORTYPE)) // Rotary Motor
//					i64Temp = i64Temp * 60;
//				i64Temp = i64Temp * i16FbDen / i32FbNum;
//				usSRegHoldBuf[PROFILEMAXVEL] = MAX_MIN_LMT(i64Temp, usSRegHoldBuf[MOTORMAXSPEED], 1);
//			}
//
//			// Acc
//			i64Temp = od_ram->x6083_profileAcceleration;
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
				i64Temp = od_ram->x60FF_targetVelocity;
				if (GetReg(usSRegHoldBuf[DRIVEMODE], MODE_MOTORTYPE)) // Rotary Motor
				{
					i64Temp = i64Temp * 60;
				}
				CiA402_TargetVelocity = (i64Temp << 14) * i16FbDen / i32FbNum / usSRegHoldBuf[MOTORMAXSPEED];
				
				if (od_ram->x6061_modesOfOperationDisplay == PROFILE_VELOCITY_MODE)
				{
					usSRegHoldBuf[WAVECMD] = CiA402_TargetVelocity;
					
					i64Temp = od_ram->x6083_profileAcceleration;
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
			CiA402_TargetTorque = (int32) od_ram->x6071_targetTorque * (int16)usSRegHoldBuf[RMSCURRENT] / (int16)1000;
			if (od_ram->x6061_modesOfOperationDisplay == PROFILE_TORQUE_MODE)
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
//            od_ram->x6041_statusword |= STATUSWORD_INTERNAL_LIMIT;
//        }
	}

	CiA402_TargetPosition = od_ram->x607A_targetPosition;
	
	/*actual position */
	if (1 == usSRegHoldBuf[FEEDBACKMODE]) // Load-side
		od_ram->x6064_positionActualValue = ((int32)usSRegInBuf[SFBACTPOS_H] << 16) + usSRegInBuf[SFBACTPOS_L];
	else
		od_ram->x6064_positionActualValue = ((int32)usSRegInBuf[ACTPOS_H] << 16) + usSRegInBuf[ACTPOS_L];
		
	/*actual velocity */
	i64Temp = (((int64)(int16)usSRegInBuf[ACTVEL] * usSRegHoldBuf[MOTORMAXSPEED] * i32FbNum) >> 14) / i16FbDen;
	if (GetReg(usSRegHoldBuf[DRIVEMODE], MODE_MOTORTYPE)) // Rotary Motor
	{
		i64Temp = i64Temp / (int16)60;
	}	
	od_ram->x606C_velocityActualValue = i64Temp;
	
	/*actual torque */
	od_ram->x6077_torqueActualValue = (int32)(int16)usSRegInBuf[ACTCUR] * 1000 / (int16)usSRegHoldBuf[RMSCURRENT]; //实际电流(0.1%额定电流)

	/*Accept new mode of operation*/
	od_ram->x6061_modesOfOperationDisplay = od_ram->x6060_modesOfOperation;
	
//#if ECAT_PROBE_ENABLED
//	/*Touch probe function*/
//	usSRegHoldBuf[PROBECONFIG] = pCiA402Axis->Objects.objProbeFunction;
//
//	/*Touch probe status*/
//	pCiA402Axis->Objects.objProbeStatus = usSRegInBuf[PROBESTATUS];
//
//	/*Touch probe 1 position positive value*/
//	pCiA402Axis->Objects.objProbe1PositionPositive = ((int32)usSRegInBuf[PROBE1DATA_H] << 16) + usSRegInBuf[PROBE1DATA_L];
//	
////		/*Touch probe 2 position positive value*/
////		pCiA402Axis->Objects.objProbe2PositionPositive = ((int32)usSRegInBuf[PROBE2DATA_H] << 16) + usSRegInBuf[PROBE2DATA_L];
//	
//	/*Digital Inputs*/
//	pCiA402Axis->Objects.objDigitalInputs = usSRegInBuf[DIGITALINPUT];
//#endif // #if ECAT_PROBE_ENABLED
}


/////////////////////////////////////////////////////////////////////////////////////////
/**
\brief    CiA402-Application
\brief check if a state transition is pending and pass desired ramp-code to CiA402TransitionAction()
\brief if this functions returns true the state transition is finished.
*////////////////////////////////////////////////////////////////////////////////////////
void CO_CiA402_Application(CO_t* co, OD_RAM_t* od_ram)
{
	if ((CiA402_LocalError_OnceFlag == 0) && (mcFaultSource != FaultNoSource))
	{
		UINT16 counter = 0;
		for (counter = 0; counter < MAX_COAXES; counter++)
		{
			LocalCOAxes[counter].i16State = STATE_FAULT_REACTION_ACTIVE;
			od_ram->x603F_errorCode = mcFaultSource;
		}
		CiA402_LocalError_OnceFlag = 1;
	}
	if (mcFaultSource == FaultNoSource)
	{
		od_ram->x603F_errorCode = 0;
	}

	// Mode of Operation (0x6060) - 1 specifies the Bit within Supported Drive Modes (0x6502)
	if (CO_NMT_getInternalState(co->NMT) == CO_NMT_OPERATIONAL
		&& (od_ram->x1006_communicationCyclePeriod != 0)
		&& ((od_ram->x6502_supportedDriveModes >> (od_ram->x6060_modesOfOperation - 1)) & 0x1)) 
	{
		CO_CiA402_DummyMotionControl(od_ram);
	}

	usSRegInBuf[CANCONTROLWORD] = od_ram->x6040_controlword;
	usSRegInBuf[CANSTATUSWORD] = od_ram->x6041_statusword;
	usSRegInBuf[FBOPMODERAW] = od_ram->x6060_modesOfOperation;
	usSRegInBuf[PCMDFBRAW_H] = od_ram->x607A_targetPosition >> 16;
	usSRegInBuf[PCMDFBRAW_L] = od_ram->x607A_targetPosition;
}


#endif //#if CO_CiA402_DEVICE
