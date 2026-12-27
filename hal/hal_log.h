/**
 * @file    hal_log.h
 * @brief   HAL - Logging / Debug API Contract
 *
 * The app layer calls only HAL_LOG(...). The actual implementation lives in
 * port/<chip>/port_log.c (sAPI_Debug) or any other backend.
 *
 * Rule: do NOT include simcom_api.h here -- only stdarg.h.
 */
#ifndef HAL_LOG_H
#define HAL_LOG_H

#include <stdarg.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  Print a debug string. Prototype matches printf.
 * @param  fmt  Format string
 * @param  ...  Format arguments
 */
void HAL_LOG_Print(const char *fmt, ...);

/**
 * @brief  Enable (1) / disable (0) mirroring logs to the USB virtual COM port (debug,1 command).
 *         Kept in RAM only; a reboot turns it off. @return 0 = OK, -1 = error
 */
int  HAL_LOG_SetUsbMirror(int on);
/** @return 1 if logs are currently mirrored to USB */
int  HAL_LOG_GetUsbMirror(void);

/** Convenience macro -- use instead of sAPI_Debug throughout app_*.c */
#define HAL_LOG(...)  HAL_LOG_Print(__VA_ARGS__)

#ifdef __cplusplus
}
#endif

#endif /* HAL_LOG_H */
