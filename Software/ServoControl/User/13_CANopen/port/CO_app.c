/*
 * CANopen main program file.
 *
 * This file is a template for other microcontrollers.
 *
 * @file        main_generic.c
 * @author      Hamed Jafarzadeh 	2022
 * 				Janez Paternoster	2021
 * @copyright   2021 Janez Paternoster
 *
 * This file is part of CANopenNode, an opensource CANopen Stack.
 * Project home page is <https://github.com/CANopenNode/CANopenNode>.
 * For more information on CANopen see <http://www.can-cia.org/>.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#include "CO_app.h"
#include "CANopen.h"
#include "CO_cia402appl.h"
#include <stdio.h>

#include "CO_storageBlank.h"
#include "OD.h"

#include <Myproject.h>

CANopenNodeFT*
    canopenNodeFT; // It will be set by canopen_app_init and will be used across app to get access to CANOpen objects

CANopenNodeFT  CanopenNodeFT;

/* Printf function of CanOpen app */
#define log_printf(macropar_message, ...) // printf(macropar_message, ##__VA_ARGS__)

/* Time Tick function of CanOpen app */
#define  GetTick()  (canopenNodeFT->timeCounter)// printf(macropar_message, ##__VA_ARGS__)

/* default values for CO_CANopenInit() */
/* Communication errors must not push the node out of NMT operational state: a single
 * transient emergency (e.g. TPDO outside SYNC window) would otherwise stop all TPDOs
 * until the next reset, see CO_NMT_Heartbeat.c "verify NMT transitions based on error register" */
#define NMT_CONTROL                                                                                                    \
    CO_NMT_STARTUP_TO_OPERATIONAL                                                                                      \
    | CO_NMT_ERR_ON_ERR_REG | CO_ERR_REG_GENERIC_ERR
#define FIRST_HB_TIME        500
#define SDO_SRV_TIMEOUT_TIME 1000
#define SDO_CLI_TIMEOUT_TIME 500
#define SDO_CLI_BLOCK        false
#define OD_STATUS_BITS       NULL

/* Global variables and objects */
CO_t* CO = NULL; /* CANopen object */

// Global variables
uint32_t time_old, time_current;
CO_ReturnError_t err;

/* This function will initilize the CANopen node */
/* baudrate: 0-1000 kbps; 1-500 kbps; 3-250 kbps; 7-125 kbps;*/
void CANOpenInit(uint8_t nodeID, uint16_t baudrate)
{
//	CanopenNodeFT.CANHandle = &hcan1;
//	CanopenNodeFT.HWInitFunction = MX_CAN1_Init;
//	CanopenNodeFT.timerHandle = &htim14;
	CanopenNodeFT.desiredNodeID = nodeID;
	CanopenNodeFT.baudrate = baudrate;
		
	/* initialize the Hardware and the CanOpen Slave Controller */
	if (canopen_app_init(&CanopenNodeFT))
	{
		Fault_Handler(FaultECatTimeOut, FLAG_ECAT);
		return;
	}
	else
	{
		Fault_Handler(FaultNoSource, FLAG_ECAT);
	}
	
#if CO_CiA402_DEVICE
	CO_CiA402_Init();
#endif // #if CO_CiA402_DEVICE
}

/* This function will basically setup the CANopen node */
int
canopen_app_init(CANopenNodeFT* _canopenNodeFT) {

    // Keep a copy global reference of canOpenSTM32 Object
    canopenNodeFT = _canopenNodeFT;

#if (CO_CONFIG_STORAGE) & CO_CONFIG_STORAGE_ENABLE
    static CO_storage_t storage;
    static CO_storage_entry_t storageEntries[] = {{.addr = &OD_PERSIST_COMM,
                                                   .len = sizeof(OD_PERSIST_COMM),
                                                   .subIndexOD = 2,
                                                   .attr = CO_storage_cmd | CO_storage_restore,
                                                   .addrNV = NULL}};
    uint8_t storageEntriesCount = sizeof(storageEntries) / sizeof(storageEntries[0]);
    uint32_t storageInitError = 0;
#endif

    /* Allocate memory */
    CO_config_t* config_ptr = NULL;
#ifdef CO_MULTIPLE_OD
    /* example usage of CO_MULTIPLE_OD (but still single OD here) */
    CO_config_t co_config = {0};
    OD_INIT_CONFIG(co_config); /* helper macro from OD.h */
    co_config.CNT_LEDS = 1;
    co_config.CNT_LSS_SLV = 1;
    config_ptr = &co_config;
#endif /* CO_MULTIPLE_OD */

    uint32_t heapMemoryUsed;
    CO = CO_new(config_ptr, &heapMemoryUsed);
    if (CO == NULL) {
        log_printf("Error: Can't allocate memory\n");
        return 1;
    } else {
        log_printf("Allocated %u bytes for CANopen objects\n", heapMemoryUsed);
    }

    canopenNodeFT->canOpenStack = CO;

#if (CO_CONFIG_STORAGE) & CO_CONFIG_STORAGE_ENABLE
    err = CO_storageBlank_init(&storage, CO->CANmodule, OD_ENTRY_H1010_storeParameters,
                               OD_ENTRY_H1011_restoreDefaultParameters, storageEntries, storageEntriesCount,
                               &storageInitError);

    if (err != CO_ERROR_NO && err != CO_ERROR_DATA_CORRUPT) {
        log_printf("Error: Storage %d\n", storageInitError);
        return 2;
    }
#endif

    canopen_app_resetCommunication();
    return 0;
}

int
canopen_app_resetCommunication() {
    /* CANopen communication reset - initialize CANopen objects *******************/
    log_printf("CANopenNode - Reset communication...\n");

    /* Wait rt_thread. */
    CO->CANmodule->CANnormal = false;

    /* Enter CAN configuration. */
    CO_CANsetConfigurationMode((void*)canopenNodeFT);
    CO_CANmodule_disable(CO->CANmodule);

    /* initialize CANopen */
    err = CO_CANinit(CO, canopenNodeFT, canopenNodeFT->baudrate);
    if (err != CO_ERROR_NO) {
        log_printf("Error: CAN initialization failed: %d\n", err);
        return 1;
    }

#if ((CO_CONFIG_LSS)&CO_CONFIG_LSS_SLAVE) != 0
    CO_LSS_address_t lssAddress = {.identity = {.vendorID = OD_PERSIST_COMM.x1018_identity.vendor_ID,
                                                .productCode = OD_PERSIST_COMM.x1018_identity.productCode,
                                                .revisionNumber = OD_PERSIST_COMM.x1018_identity.revisionNumber,
                                                .serialNumber = OD_PERSIST_COMM.x1018_identity.serialNumber}};
    err = CO_LSSinit(CO, &lssAddress, &canopenNodeFT->desiredNodeID, &canopenNodeFT->baudrate);
    if (err != CO_ERROR_NO) {
        log_printf("Error: LSS slave initialization failed: %d\n", err);
        return 2;
    }
#endif

    canopenNodeFT->activeNodeID = canopenNodeFT->desiredNodeID;
    uint32_t errInfo = 0;

    err = CO_CANopenInit(CO,                   /* CANopen object */
                         NULL,                 /* alternate NMT */
                         NULL,                 /* alternate em */
                         OD,                   /* Object dictionary */
                         OD_STATUS_BITS,       /* Optional OD_statusBits */
                         NMT_CONTROL,          /* CO_NMT_control_t */
                         FIRST_HB_TIME,        /* firstHBTime_ms */
                         SDO_SRV_TIMEOUT_TIME, /* SDOserverTimeoutTime_ms */
                         SDO_CLI_TIMEOUT_TIME, /* SDOclientTimeoutTime_ms */
                         SDO_CLI_BLOCK,        /* SDOclientBlockTransfer */
                         canopenNodeFT->activeNodeID, &errInfo);
    if (err != CO_ERROR_NO && err != CO_ERROR_NODE_ID_UNCONFIGURED_LSS) {
        if (err == CO_ERROR_OD_PARAMETERS) {
            log_printf("Error: Object Dictionary entry 0x%X\n", errInfo);
        } else {
            log_printf("Error: CANopen initialization failed: %d\n", err);
        }
        return 3;
    }

    err = CO_CANopenInitPDO(CO, CO->em, OD, canopenNodeFT->activeNodeID, &errInfo);
    if (err != CO_ERROR_NO) {
        if (err == CO_ERROR_OD_PARAMETERS) {
            log_printf("Error: Object Dictionary entry 0x%X\n", errInfo);
        } else {
            log_printf("Error: PDO initialization failed: %d\n", err);
        }
        return 4;
    }

    /* Configure Timer interrupt function for execution every 1 millisecond */
//    HAL_TIM_Base_Start_IT(canopenNodeFT->timerHandle); //1ms interrupt
    canopenNodeFT->timeEnable = 1;

    /* Configure CAN transmit and receive interrupt */

    /* Configure CANopen callbacks, etc */
    if (!CO->nodeIdUnconfigured) {

#if (CO_CONFIG_STORAGE) & CO_CONFIG_STORAGE_ENABLE
        if (storageInitError != 0) {
            CO_errorReport(CO->em, CO_EM_NON_VOLATILE_MEMORY, CO_EMC_HARDWARE, storageInitError);
        }
#endif
    } else {
        log_printf("CANopenNode - Node-id not initialized\n");
    }

    /* start CAN */
    CO_CANsetNormalMode(CO->CANmodule);

    log_printf("CANopenNode - Running...\n");
//    fflush(stdout); // 清空输出缓冲区
    time_old = time_current = GetTick();
    return 0;
}

void
canopen_app_process() {
    /* loop for normal program execution ******************************************/
    /* get time difference since last function call */
    time_current = GetTick();

    if ((time_current - time_old) > 0) { // Make sure more than 1ms elapsed
        /* CANopen process */
        CO_NMT_reset_cmd_t reset_status;
        uint32_t timeDifference_us = (time_current - time_old) * TIMEINTER;
        time_old = time_current;
        reset_status = CO_process(CO, false, timeDifference_us, NULL);
        
#if (((CO_CONFIG_LEDS)&CO_CONFIG_LEDS_ENABLE) != 0) || defined CO_DOXYGEN
        canopenNodeFT->outStatusLEDRed = CO_LED_RED(CO->LEDs, CO_LED_CANopen);
        canopenNodeFT->outStatusLEDGreen = CO_LED_GREEN(CO->LEDs, CO_LED_CANopen);
#endif

        if (reset_status == CO_RESET_COMM) {
            /* delete objects from memory */
//        	HAL_TIM_Base_Stop_IT(canopenNodeFT->timerHandle);
        	canopenNodeFT->timeEnable = 0;
            CO_CANsetConfigurationMode((void*)canopenNodeFT);
            CO_delete(CO);
            log_printf("CANopenNode Reset Communication request\n");
            canopen_app_init(canopenNodeFT); // Reset Communication routine
        } else if (reset_status == CO_RESET_APP) {
            log_printf("CANopenNode Device Reset\n");
//            HAL_NVIC_SystemReset(); // Reset the FT Microcontroller
        }
#if CO_CiA402_DEVICE
        CO_CiA402_StateMachine(CO, &OD_RAM);
#endif
    }
}

/* Thread function executes in constant intervals, this function can be called from FreeRTOS tasks or Timers ********/
void
canopen_app_interrupt(void) {
	if (canopenNodeFT->timeEnable == 0)
		return;
	
	canopenNodeFT->timeCounter++;
	
    CO_LOCK_OD(CO->CANmodule);
    if (!CO->nodeIdUnconfigured && CO->CANmodule->CANnormal) {
        bool_t syncWas = false;
        /* get time difference since last function call */
        uint32_t timeDifference_us = TIMEINTER; // 1ms second

#if (CO_CONFIG_SYNC) & CO_CONFIG_SYNC_ENABLE
        // 判断实际的同步周期是多少
        if (CO_FLAG_READ(CO->SYNC->CANrxNew)) {
        	if (ABS(OD_RAM.x1006_communicationCyclePeriod - CO->SYNC->timer)
        		> ABS(OD_RAM.x1006_communicationCyclePeriod / 3 * 2 - CO->SYNC->timer))
        	{
        		usSRegInBuf[FBSYNCACT] = OD_RAM.x1006_communicationCyclePeriod / 3 * 2;
        	}
        	else
        	{
        		usSRegInBuf[FBSYNCACT] = OD_RAM.x1006_communicationCyclePeriod;
        	}
        }
        syncWas = CO_process_SYNC(CO, timeDifference_us, NULL);
        
        if (syncWas)
        {
        	EcatCSPVar.ExcCnt = EcatCSPVar.SYNCPeriodRatio >> 1;
        }
#endif     
#if (CO_CONFIG_PDO) & CO_CONFIG_RPDO_ENABLE
        CO_process_RPDO(CO, syncWas, timeDifference_us, NULL);
#endif   
#if CO_CiA402_DEVICE
		CO_CiA402_Application(CO, &OD_RAM);
#endif     
#if (CO_CONFIG_PDO) & CO_CONFIG_TPDO_ENABLE
        CO_process_TPDO(CO, syncWas, timeDifference_us, NULL);
#endif

        /* Further I/O or nonblocking application code may go here. */
    }
    CO_UNLOCK_OD(CO->CANmodule);
}

/* loop for normal program execution */
void CANOpenProcess()
{
	if (mcRegParam.WorkMode == COMM_ECAT)
	{
		if (mcRegParam.WorkMode_Pre != COMM_ECAT)
		{
			CAN_Enable();
		}
		canopen_app_process();
		usSRegInBuf[ECCOMMSTATE] = CO_NMT_getInternalState(CO->NMT); // -1:unknown; 0:init; 127: Pre-OP; 5: OP; 4: Stopped
	}
	else
	{
#if !COMM_CAN_ENABLED
		CAN_Disable();
#endif
		usSRegInBuf[ECCOMMSTATE] = 0xFFFF;
	}
}


void CANOpenInterrupt()
{
	if (mcRegParam.WorkMode == COMM_ECAT)
	{
		canopen_app_interrupt();
	}
}
