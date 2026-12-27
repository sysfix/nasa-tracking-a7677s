/**
 * @file    hal_os.h
 * @brief   HAL - OS Abstraction: Task, Sleep, Mutex, MsgQueue, Memory, Reset
 */
#ifndef HAL_OS_H
#define HAL_OS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Opaque handles ---- */
typedef void *HalTaskRef_t;
typedef void *HalMutexRef_t;
typedef void *HalMsgQRef_t;

/* ---- Power up reason ---- */
typedef enum {
    HAL_POWER_UP_NORMAL = 0,
    HAL_POWER_UP_SOFTWARE_RESET,
    HAL_POWER_UP_RESET_KEY,
    HAL_POWER_UP_POWER_KEY
} HalPowerUpReason_t;

/* ---- Constants ---- */
#define HAL_OS_WAIT_FOREVER  0xFFFFFFFFu
#define HAL_OS_NO_WAIT       0u
#define HAL_TICKS_PER_SEC    200u          /* SIMCom OpenCPU: 200 tick/s */

/* ---- Task ---- */
int HAL_OS_TaskCreate(HalTaskRef_t *ref, void *stack, uint32_t stackSize,
                      int priority, const char *name,
                      void (*fn)(void *), void *arg);

void HAL_OS_TaskSleep(uint32_t ticks);
void HAL_OS_SysReset(void);

/**
 * @brief  Enable the module hardware watchdog (simcom_wtd.h). After enabling, call
 *         HAL_OS_HwWatchdogFeed() more often than the configured period, otherwise
 *         the module resets itself. There is no way to disable it while the app is running.
 * @param  periodReg period register value (bits 3:0); 0x04 = 16 seconds per SDK demo
 * @return 0 = OK, -1 = error
 */
int  HAL_OS_HwWatchdogStart(uint8_t periodReg);
void HAL_OS_HwWatchdogFeed(void);

/**
 * @brief  Allow (1) / forbid (0) the module to enter system sleep (sAPI_SystemSleepSet).
 *         When allowed, the module sleeps when every task is waiting and wakes when a
 *         task timer expires, network / SMS data arrives, or a GPIO wakeup interrupt fires.
 *         The module does not sleep while USB is connected.
 * @return 0 = OK, -1 = error
 */
int  HAL_OS_SystemSleepEnable(int enable);
/** @return current system-sleep flag (sAPI_SystemSleepGet): 1 = allowed */
int  HAL_OS_SystemSleepIsEnabled(void);
/** @return 1 if USB is connected (VBUS high) -- module cannot sleep, 0 otherwise */
int  HAL_OS_UsbConnected(void);
uint32_t HAL_OS_GetTick(void);
HalPowerUpReason_t HAL_OS_GetPowerUpReason(void);
/**
 * Raw PMIC codes (sc_power.h), used to diagnose reboot.
 * Power-up: 1 = RESET_KEY (reset pin / watchdog), 2 = POWER_KEY (power applied),
 *      3 = SOFTWARE_RESET, 4 = RTC_ALARM, 5 = ERR.
 * Previous power-down: 1 = power key held, 2 = VRTC low, 3 = over-temperature,
 *      4 = VSYS undervoltage, 5 = PMIC watchdog timeout, 6 = reset key held,
 *      7 = VSYS overvoltage, 8 = ERR (unknown). 0 = could not read.
 */
int HAL_OS_GetPowerUpRaw(void);
int HAL_OS_GetPowerDownRaw(void);

/* ---- Mutex ---- */
int  HAL_OS_MutexCreate(HalMutexRef_t *m);
void HAL_OS_MutexLock(HalMutexRef_t m);
void HAL_OS_MutexUnlock(HalMutexRef_t m);

/* ---- Message Queue ---- */
int HAL_OS_MsgQCreate(HalMsgQRef_t *q, const char *name,
                      uint32_t msgSize, uint32_t depth);

int HAL_OS_MsgQSend(HalMsgQRef_t q, const void *msg, uint32_t timeoutTicks);
int HAL_OS_MsgQRecv(HalMsgQRef_t q,       void *msg, uint32_t timeoutTicks);

/* ---- Memory ---- */
void *HAL_OS_Malloc(uint32_t size);
void  HAL_OS_Free(void *ptr);

/* ---- URC Registration ---- */
void HAL_OS_UrcRegister(HalMsgQRef_t q, uint32_t mask);

#ifdef __cplusplus
}
#endif

#endif /* HAL_OS_H */
