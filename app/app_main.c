/**
  ******************************************************************************
  * @file    app_main.c
  * @brief   NASA Tracking application startup: APP_Main() initializes and creates the tasks
  *
  * Note: This file does NOT #include any SDK header (including api_map.h).
  * The SDK entry point (userSpaceEntry, ApiMapInit) is in port/<chip>/port_entry.c,
  * and calls APP_Main() after the SDK function table is loaded.
  ******************************************************************************
  */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>

#include "app_main.h"

/* HAL layer */
#include "hal/hal_log.h"
#include "hal/hal_os.h"
#include "hal/hal_net.h"
#include "hal/hal_gnss.h"
#include "hal/hal_sms.h"

#include "drv_en25qh64a.h"
#include "drv_lis3dsh.h"
#include "app_config.h"
#include "app_utils.h"
#include "app_gps.h"
#include "app_sms.h"
#include "app_cfg.h"
#include "app_nasa.h"
#include "app_indication.h"
#include "app_sim.h"
#include "app_com.h"

/* --- SMS URC task --- */
static HalTaskRef_t gSmsRecvTask = NULL;
static uint8_t      gSmsRecvTaskStack[1024 * 8];
static HalSmsRspQ_t gSmsMsgQueue = NULL;
// SMS receive task
static void SmsReceiverTask(void *argv)
{
    HalSmsUrcEvent_t evt;
    (void)argv;

    HAL_LOG("SmsReceiverTask start");

    /* Create internal URC queue */
    if (HAL_SMS_CreateUrcQueue(&gSmsMsgQueue) != 0) return;

    /* Wait for SIM ready and configure CNMI */
    if (SMS_EnsureReady() != 0) {
        HAL_LOG("SmsReceiverTask: SMS modem config fail (continue)");
    }

    /* Register to receive SMS URCs */
    HAL_SMS_RegisterUrc(gSmsMsgQueue, HAL_SMS_URC_MASK_NEW | HAL_SMS_URC_MASK_FLASH);
    HAL_OS_TaskSleep(200);

    while (1) {
        /* SIM insert / remove without URC: poll periodically (self rate-limited). Deep sleep
         * turns radio off (CFUN=4): do not poll, to avoid mistaking it for SIM removal then toggling radio */
        if (!NASA_IsSleeping()) SIM_Poll();

        /* Deep sleep: wait 60 s / loop (no SMS because radio is off) */
        if (HAL_SMS_RecvUrc(gSmsMsgQueue, &evt,
                            NASA_IsSleeping() ? SLEEP_IDLE_TASK_SEC * HAL_TICKS_PER_SEC : HAL_TICKS_PER_SEC) != 0)
            continue;

        if (evt.type == HAL_SMS_URC_NEW_MSG && evt.index > 0) {
            char smsBuf[256] = {0};
            if (HAL_SMS_Read(evt.index, smsBuf, sizeof(smsBuf)) == 0) {
                SMS_ExtractAndExecuteSmsBody(smsBuf, "SMS");
            }
            HAL_SMS_Delete(evt.index);
        } else if (evt.type == HAL_SMS_URC_FLASH_MSG) {
            SMS_ExtractAndExecuteSmsBody(evt.body, "SMS_FLASH");
        }
    }
}

/* --- NASA reporter task --- */
static HalTaskRef_t s_nasaReportTaskRef = NULL;
static uint8_t      s_nasaReportTaskStack[1024 * 10];

static void sTask_NasaReport(void *argv)
{
    (void)argv;
    NASA_Init();
    for (;;) {
        NASA_RunStep();
    }
}

/**
 * Application startup: called once from the port entry point after the SDK is ready.
 */
void APP_Main(void)
{
    HAL_LOG(" NASA_TRACKING %s", NASA_FW_CODE);
    HAL_OS_TaskSleep(APP_STARTUP_DELAY_SEC * HAL_TICKS_PER_SEC);
    HAL_LOG("==== NASA FW %s HW %s A7677S ====", NASA_FW_CODE, NASA_HW_CODE);

    EN25_Init();    // Initialize Flash
    CFG_Init();     // Initialize config (before LIS3DSH: na,43,off may already have disabled the sensor)
    if (!CFG_GetAccelEnabled()) {
        HAL_LOG("[LIS3DSH] disabled (na,43,off) -> power down %s", LIS3DSH_PowerDown() == 0 ? "OK" : "fail");
    } else if (LIS3DSH_Init() == 0) { // Initialize accelerometer (if absent, run as before)
        int16_t d[3] = {0};
        int st = LIS3DSH_SelfTest(d);
        HAL_LOG("[LIS3DSH] self-test %s: dX=%d dY=%d dZ=%d mg",
                st == 0 ? "PASS" : (st > 0 ? "OUT OF RANGE" : "ERROR"), d[0], d[1], d[2]);
    }
    GPS_Init();     // Initialize GPS
    SMS_Init();     // Initialize SMS

    /* Initialize network via HAL -- do not call sAPI_NetworkInit directly */
    HAL_NET_Init(); // Initialize network
    HAL_NET_NitzEnable();// Initialize NITZ
    HAL_GNSS_SetMode(CFG_GetGnssMode()); // Saved constellation (cmd 3), applied when GNSS is powered on
    HAL_GNSS_SetStaticHold(GNSS_STATIC_HOLD_CMS); // Chip holds position while stationary
    HAL_GNSS_SetNoUrcRestartSec(GNSS_NO_URC_RESTART_SEC); // Restart GNSS when the chip goes silent
    HAL_GNSS_UrcListenerStart(); // Initialize GPS URC

    INDICATION_TaskStart(); // Initialize LEDs
    COM_TaskStart();        // Configuration over USB virtual COM (na,... / sa,...)

    if (s_nasaReportTaskRef == NULL) {
        if (HAL_OS_TaskCreate(&s_nasaReportTaskRef, s_nasaReportTaskStack,
                              sizeof(s_nasaReportTaskStack), 15, "nasa_reporter",
                              sTask_NasaReport, NULL) != 0) {
            s_nasaReportTaskRef = NULL;
            HAL_LOG("[NASA Reporter] create task fail");
        } else {
            HAL_LOG("[NASA Reporter] create task OK");
        }
    }
    // SMS receive task
    if (HAL_OS_TaskCreate(&gSmsRecvTask, gSmsRecvTaskStack, sizeof(gSmsRecvTaskStack),
                          18, "SmsRecvTask", SmsReceiverTask, NULL) != 0) {
        gSmsRecvTask = NULL;
        HAL_LOG("SmsRecvTask create fail");
    } else {
        HAL_LOG("SmsRecvTask create OK");
    }
}
/* Override C library abort() */
void abort(void)
{
    /* Unattended device: self-reset instead of hanging forever */
    HAL_LOG("abort!!! -> SysReset");
    NASA_SysReset(RST_CAUSE_ABORT);
    while (1);
}
