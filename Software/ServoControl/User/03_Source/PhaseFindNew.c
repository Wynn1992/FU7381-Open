/*
 * Copyright (c) 2021-2026 Fortior Technology Co., Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * File Name     : PhaseFindNew.c
 * Author        : Summer
 * Date          : 2021-11-13
 * Description   : define some new function for phasefind.
 *
 * Record        :
 * V1.0, 2021-11-13, Summer: Created file
 */


/********************************************************************************
* Header Definition
********************************************************************************/
#include "PhaseFind.h"


/********************************************************************************
* Internal Routine Prototypes
********************************************************************************/

/**
 * @brief      Sets commutation angle to 180 degrees and increases current until a movement of set electrical angle is detected. Divides the angle by half and repeats until no movement occurs at maximum current.
 */
void Motor_PhaseFind_SmoothStart(void)
{
	int32 qepAngleDelta;
	// State Machine
	if (mcDoPhaseFind.State <= 1) // Increase IdRef
	{
		mcDoPhaseFind.State = 1;
		NFOC_THETAH = mcElecAng.FOCTheta;
		qepAngleDelta = *mcDoPhaseFind.pQepAngle - mcDoPhaseFind.QepAngleComp;
		if (qepAngleDelta < 0)  // get abs(qepAngleDelta)
			qepAngleDelta = -qepAngleDelta;

		if (mcDoPhaseFind.IdRef < mcDoPhaseFind.IdTarget)
			mcDoPhaseFind.IdRef += mcDoPhaseFind.IdStep;
		else
			mcDoPhaseFind.TimeCounter++;

		if (qepAngleDelta > (int32)mcDoPhaseFind.MoveLimit || mcDoPhaseFind.TimeCounter > mcDoPhaseFind.WorkTime)
		{
			mcDoPhaseFind.IdRef = 0;
			mcDoPhaseFind.TimeCounter = 0;

			if (qepAngleDelta == 0) // No change of encoder value
				mcDoPhaseFind.ErrorCounter++;
			else // Any change of encoder will not cause encoder error
				mcDoPhaseFind.ErrorCounter = 0;
			if (mcDoPhaseFind.ErrorCounter > 3)
				mcDoPhaseFind.Error = PFERR_NOMOVE;

			if (mcDoPhaseFind.PhaseInc < 8192 && qepAngleDelta <= (mcDoPhaseFind.MoveLimit >> 4)) // little change of encoder value
			{
				mcDoPhaseFind.State = 2;
				mcDoPhaseFind.NextState = 3;
			}
			else
			{
				if ((*mcDoPhaseFind.pQepAngle > mcDoPhaseFind.QepAngleComp && !mcElecAng.ElecAngDir) ||
					(*mcDoPhaseFind.pQepAngle < mcDoPhaseFind.QepAngleComp && mcElecAng.ElecAngDir))
					mcElecAng.ElecAngOffset += mcDoPhaseFind.PhaseInc;
				else
					mcElecAng.ElecAngOffset -= mcDoPhaseFind.PhaseInc;

				mcDoPhaseFind.PhaseInc >>= 1;
				mcDoPhaseFind.State = 2;
				if (mcDoPhaseFind.PhaseInc < 180) // 1 elec degree
					mcDoPhaseFind.NextState = 3;
				else
					mcDoPhaseFind.NextState = 1;
			}
		}
	}
	else if (mcDoPhaseFind.State == 2)  // delay for a while
	{
		NFOC_THETAH = mcElecAng.FOCTheta;
		mcDoPhaseFind.TimeCounter++;
		if (ABS(*mcDoPhaseFind.pActVel) < 50 && mcDoPhaseFind.TimeCounter > mcDoPhaseFind.SuspendTime)
		{
			mcDoPhaseFind.TimeCounter = 0;
			mcDoPhaseFind.QepAngleComp = *mcDoPhaseFind.pQepAngle;
			//			mcDoPhaseFind.IdRef = mcDoPhaseFind.IdTarget >> 4;
			mcDoPhaseFind.State = mcDoPhaseFind.NextState;
		}
	}
	else if (mcDoPhaseFind.State == 3)  // give a large and long current
	{
		if (mcDoPhaseFind.IdRef < mcDoPhaseFind.IdTarget)
			mcDoPhaseFind.IdRef += mcDoPhaseFind.IdStep;
		else
		{
			mcDoPhaseFind.TimeCounter++;
			if (mcDoPhaseFind.TimeCounter > mcDoPhaseFind.TimeStamp)
			{
				mcDoPhaseFind.IdRef = 0;
				mcElecAng.ElecAngOffset += mcElecAng.FOCTheta - NFOC_THETAH;
				mcElecAng.FOCThetaPos = mcElecAng.ElecAngOffset; // Store ElecAngOffset
				mcElecAng.ElecAngOffset += DEGREE_90;
				mcElecAng.FOCThetaFlag = 0;
				mcDoPhaseFind.TimeCounter = 0;
				mcDoPhaseFind.State = 2;
				mcDoPhaseFind.NextState = 4;
			}
		}
	}
	else if (mcDoPhaseFind.State == 4)  // verify
	{
		NFOC_THETAH = mcElecAng.FOCTheta;

		qepAngleDelta = *mcDoPhaseFind.pQepAngle - mcDoPhaseFind.QepAngleComp;
		if (qepAngleDelta < 0)  // get abs(qepAngleDelta)
			qepAngleDelta = -qepAngleDelta;

		if (mcDoPhaseFind.IdRef < mcDoPhaseFind.IdTarget)
			mcDoPhaseFind.IdRef += mcDoPhaseFind.IdStep;
		else
			mcDoPhaseFind.TimeCounter++;

		if (qepAngleDelta > (int32)(mcDoPhaseFind.MoveLimit >> 1) || mcDoPhaseFind.TimeCounter > mcDoPhaseFind.WorkTime)
		{
			mcDoPhaseFind.IdRef = 0;
			mcDoPhaseFind.TimeCounter = 0;

			mcDoPhaseFind.Cnt++;
			if ((mcDoPhaseFind.Cnt == 1) && (qepAngleDelta <= 1 || qepAngleDelta < (int32)(mcDoPhaseFind.MoveLimit >> 4) ||
				(*mcDoPhaseFind.pQepAngle > mcDoPhaseFind.QepAngleComp && !mcElecAng.ElecAngDir) ||
				(*mcDoPhaseFind.pQepAngle < mcDoPhaseFind.QepAngleComp && mcElecAng.ElecAngDir)))
			{
				mcDoPhaseFind.Error = PFERR_DIRERR;
				mcElecAng.ElecAngOffset = mcElecAng.FOCThetaPos; // Restore ElecAngOffset
				mcDoPhaseFind.State = 5;
			}
			else if ((mcDoPhaseFind.Cnt == 2) && (qepAngleDelta <= 1 || qepAngleDelta < (int32)(mcDoPhaseFind.MoveLimit >> 4) ||
				(*mcDoPhaseFind.pQepAngle < mcDoPhaseFind.QepAngleComp && !mcElecAng.ElecAngDir) ||
				(*mcDoPhaseFind.pQepAngle > mcDoPhaseFind.QepAngleComp && mcElecAng.ElecAngDir)))
			{
				mcDoPhaseFind.Error = PFERR_DIRERR;
				mcElecAng.ElecAngOffset = mcElecAng.FOCThetaPos; // Restore ElecAngOffset
				mcDoPhaseFind.State = 5;
			}
			else
			{
				if (mcDoPhaseFind.Cnt == 1)
				{
					mcElecAng.ElecAngOffset -= DEGREE_180;
					mcDoPhaseFind.State = 2;
					mcDoPhaseFind.NextState = 4;
				}
				else if (mcDoPhaseFind.Cnt > 1)
				{
					mcElecAng.ElecAngOffset = mcElecAng.FOCThetaPos; // Restore ElecAngOffset
					mcDoPhaseFind.State = 2;
					mcDoPhaseFind.NextState = 5;
				}
			}
		}
	}
	else //  if(mcDoPhaseFind.State == 5) // Finish SmoothStart
	{
		mcDoPhaseFind.FinishFlag = 1;
	}
}