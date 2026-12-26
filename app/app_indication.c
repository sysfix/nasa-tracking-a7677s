/**
 * @file app_indication.c
 * @brief LED / ACC Status Indication Module -- NASA Tracking
 *
 * Manages status LEDs (GNSS, NET, PWR), reads the ACC input pin with debounce,
 * synchronizes relay DOUT, and monitors Watchdog timeout.
 */
#include "hal/hal_log.h"
#include "hal/hal_os.h"
#include "hal/hal_gpio.h"
#include "hal/hal_net.h"
#include "hal/hal_gnss.h"
#include "app_config.h"
#include "app_gps.h"
#include "app_cfg.h"
#include "app_network.h"
#include "app_nasa.h"
#include "app_indication.h"
#include "app_backup.h"
#include <stddef.h>

static HalTaskRef_t s_gpioStatusTaskRef = NULL;
static uint8_t      s_gpioStatusTaskStack[1024 * 4];
/* Deep sleep: gpio_status waits on this queue; nasa_reporter sends when waking */
static HalMsgQRef_t s_gpioWakeQ = NULL;

void INDICATION_Wake(void)
{
    uint32_t msg[4] = {0}; /* size of SDK SIM_MSG_T */
    if (s_gpioWakeQ) (void)HAL_OS_MsgQSend(s_gpioWakeQ, msg, HAL_OS_NO_WAIT);
}

/* Falling-edge interrupt on the ACC pin (active-low: ACC on) wakes the module while asleep */
static void AccWakeIsr(void)
{
    NASA_AccIrq();
}

static void sTask_GpioStatusIndication(void *argv)
{
    int blinkPhase    = 0;
    int blinkSlow     = 0;
    uint8_t last_csq  = 0;
    int csq_poll_cnt  = 300; /* read CSQ on the first loop */

    int lastRawAcc    = -1;
    int accDebounce   = 0;
    int s_accVal      = 0;
    int accReadErr    = 0;
    int hwWdtOn       = 0;
    int gnssHangLogged = 0;

    (void)argv;

    /* Configure GPIO via HAL -- independent of SC_GPIOConfiguration */
    HAL_GPIO_Config(GPIO_LED_GNSS, HAL_GPIO_OUT, HAL_GPIO_PULL_UP);
    HAL_GPIO_Config(GPIO_LED_NET,  HAL_GPIO_OUT, HAL_GPIO_PULL_UP);
    if (GPIO_LED_PWR != FLASH_SPI_CS_PIN) {
        HAL_GPIO_Config(GPIO_LED_PWR, HAL_GPIO_OUT, HAL_GPIO_PULL_UP);
        HAL_GPIO_Write(GPIO_LED_PWR, 1);
    }
    HAL_GPIO_Config(GPIO_DOUT,   HAL_GPIO_OUT, HAL_GPIO_PULL_UP);
    HAL_GPIO_Config(GPIO_ACC_IN, HAL_GPIO_IN,  HAL_GPIO_PULL_UP);
    /* If the pin cannot wake, nasa_reporter still reads the pin every SLEEP_POLL_SEC seconds while asleep */
    if (HAL_GPIO_WakeupEnable(GPIO_ACC_IN, HAL_GPIO_EDGE_FALL, AccWakeIsr) != 0) {
        HAL_LOG("[ACC] wakeup interrupt not available on pin %d, polling only", GPIO_ACC_IN);
    }
    HAL_GPIO_Write(GPIO_DOUT, CFG_GetDout() ? 1 : 0);
    if (HAL_OS_MsgQCreate(&s_gpioWakeQ, "gpio_wake", 4 * sizeof(uint32_t), 2) != 0) {
        s_gpioWakeQ = NULL;
        HAL_LOG("[GPIO Status] wake queue create fail, sleep wait by timer");
    }

    while (1) {
        int silent     = CFG_GetSilentMode();
        int accLevel;
        int currentAcc;

        if (NASA_IsSleeping()) {
            /* Deep sleep: do not filter ACC, do not read CSQ, do not blink LEDs, do not feed
             * the software watchdog (nasa_reporter reads the ACC pin / accelerometer
             * and feeds it). Only wake every SLEEP_IDLE_TASK_SEC seconds to watch nasa_reporter hang */
            uint32_t msg[4];
            HAL_GPIO_Write(GPIO_LED_GNSS, 0);
            HAL_GPIO_Write(GPIO_LED_NET,  0);
            if (GPIO_LED_PWR != FLASH_SPI_CS_PIN) HAL_GPIO_Write(GPIO_LED_PWR, 0);
            if (NASA_IsWatchdogTimeout()) {
                HAL_LOG("[WATCHDOG] Task nasa_reporter timeout >180s while asleep! SysReset...");
                NASA_SysReset(RST_CAUSE_SWWDT_SLEEP);
            }
            if (s_gpioWakeQ) {
                (void)HAL_OS_MsgQRecv(s_gpioWakeQ, msg, SLEEP_IDLE_TASK_SEC * HAL_TICKS_PER_SEC);
            } else {
                HAL_OS_TaskSleep(SLEEP_IDLE_TASK_SEC * HAL_TICKS_PER_SEC);
            }
            continue;
        }

        accLevel   = HAL_GPIO_Read(GPIO_ACC_IN);
        /* Active-low: GPIO_ACC_IN LOW = ACC ON */
        currentAcc = (accLevel == 0) ? 1 : 0;

        if (accLevel < 0) {
            /* Read failed: keep the previous ACC state, do not treat as ACC OFF */
            if (accReadErr++ % 20 == 0) {
                HAL_LOG("[ACC] read pin %d fail (x%d)", GPIO_ACC_IN, accReadErr);
            }
        } else if (lastRawAcc == -1) {
            lastRawAcc = currentAcc;
            s_accVal   = currentAcc;
            NASA_SetAcc(s_accVal);
            GPS_SetAccOn(s_accVal);
            HAL_LOG("[ACC] init %d (pin %d level %d)", s_accVal, GPIO_ACC_IN, accLevel);
        } else if (currentAcc == lastRawAcc) {
            if (currentAcc != s_accVal) {
                accDebounce++;
                if (accDebounce >= ACC_DEBOUNCE_CYCLES) {
                    s_accVal    = currentAcc;
                    accDebounce = 0;
                    NASA_SetAcc(s_accVal);
                    GPS_SetAccOn(s_accVal);
                    HAL_LOG("[ACC] %d", s_accVal);
                }
            } else {
                accDebounce = 0;
            }
        } else {
            lastRawAcc  = currentAcc;
            accDebounce = 1;
        }

        /* Has signal: read CSQ every 150 s; no signal: every 5 s (previously every 0.5 s loop;
         * a slow CSQ read delayed watchdog feeding) */
        if (++csq_poll_cnt >= ((last_csq == 0) ? 10 : 300)) {
            HAL_NET_GetCsq(&last_csq);
            csq_poll_cnt = 0;
        }

        blinkPhase++;
        if ((blinkPhase % 2) == 0) blinkSlow = !blinkSlow;

        if (silent) {
            HAL_GPIO_Write(GPIO_LED_GNSS, 0);
            HAL_GPIO_Write(GPIO_LED_NET,  0);
            if (GPIO_LED_PWR != FLASH_SPI_CS_PIN) HAL_GPIO_Write(GPIO_LED_PWR, 0);
        } else {
            int sats  = GPS_GetSatellitesCount();
            int gpsOk = (sats >= 5);
            HAL_GPIO_Write(GPIO_LED_GNSS, gpsOk ? blinkSlow : 1);

            if (Network_IsConnected() && NASA_IsSessionActive()) {
                HAL_GPIO_Write(GPIO_LED_NET, blinkSlow);
            } else if (last_csq >= 1 && last_csq <= 31) {
                HAL_GPIO_Write(GPIO_LED_NET, 1);
            } else {
                HAL_GPIO_Write(GPIO_LED_NET, 0);
            }

            /* Power LED = backup storage state: on = internal memory (EFS),
             * blink = external memory (SPI flash), off = both failed */
            if (GPIO_LED_PWR != FLASH_SPI_CS_PIN) {
                int media = Backup_GetMedia();
                int pwrLed = (media == BACKUP_MEDIA_FLASH) ? blinkSlow :
                             (media == BACKUP_MEDIA_EFS)   ? 1 : 0;
                HAL_GPIO_Write(GPIO_LED_PWR, pwrLed);
            }
        }

        if (NASA_IsWatchdogTimeout()) {
            HAL_LOG("[WATCHDOG] Task nasa_reporter timeout >180s! SysReset...");
            NASA_SysReset(RST_CAUSE_SWWDT);
        }

#if HW_WDT_ENABLE
        /* Hardware watchdog: catch the case where this task (or the whole application)
         * hangs, when the software watchdog above can no longer run */
        if (!hwWdtOn) {
            if (NASA_IsStarted() && HAL_OS_HwWatchdogStart(HW_WDT_PERIOD_REG) == 0) {
                hwWdtOn = 1;
            }
        } else if (HAL_GNSS_GetTaskAliveAgeSec() < GNSS_TASK_HANG_SEC) {
            HAL_OS_HwWatchdogFeed();
        } else if (!gnssHangLogged) {
            /* gnss_task hung (cannot restart GNSS itself): stop feeding to force a reset */
            HAL_LOG("[WDT] gnss_task hang %lus -> stop feeding, hardware reset",
                    (unsigned long)HAL_GNSS_GetTaskAliveAgeSec());
            NASA_SaveResetCause(RST_CAUSE_GNSS_HANG);
            gnssHangLogged = 1;
        }
#endif

        HAL_GPIO_Write(GPIO_DOUT, CFG_GetDout() ? 1 : 0);
        HAL_OS_TaskSleep(100);
    }
}

int INDICATION_TaskStart(void)
{
    if (s_gpioStatusTaskRef != NULL) return 0;

    if (HAL_OS_TaskCreate(&s_gpioStatusTaskRef, s_gpioStatusTaskStack,
                          sizeof(s_gpioStatusTaskStack), 20, "gpio_status",
                          sTask_GpioStatusIndication, NULL) != 0) {
        s_gpioStatusTaskRef = NULL;
        HAL_LOG("[GPIO Status] create task fail");
        return -1;
    }

    HAL_LOG("[GPIO Status] create task OK");
    return 0;
}
