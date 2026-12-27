#ifndef APP_UTILS_H
#define APP_UTILS_H

#include "hal/hal_gnss.h"
#include <stdint.h>

uint32_t Buffer_GetChecksum(const uint8_t *buffer, uint32_t length);
uint32_t GetTickNow(void);
/** Add / subtract seconds from a date-time, rolling over day / month / year */
void UTIL_AddSecondsToDateTime(HalDateTime_t *t, int32_t sec);
/** Seconds since 2000-01-01; 0 if the date-time is outside 2020..2100 or invalid */
uint32_t UTIL_DateTimeToSec(const HalDateTime_t *t);
/** Parse "YYYY-MM-DD HH:MM:SS"; @return 0 if valid */
int UTIL_ParseDateTime(const char *s, HalDateTime_t *out);
/** Set RTC = local (Vietnam time) if the RTC has no time yet or drifts by > RTC_MAX_DRIFT_SEC;
 *  src is for logging. @return 1 if the RTC was written */
int UTIL_CorrectRtc(const HalDateTime_t *local, const char *src);
int IsDigitChar(char c);
int Parse2Digits(const char *s);
int ParseDateTimeFromUrcTokens(const char *dateToken, const char *timeToken, HalDateTime_t *out);
void BuildDateTimeAutoFallback(char *dateTime, uint32_t dateTimeSize);
void TriggerNtpSyncIfNeeded(void);
void NitzEnableFromNetwork(void);
/** 1 = deep sleep: ntp_sync task waits longer (does not wake every second) */
void UTIL_SetLowPower(int on);

#endif /* APP_UTILS_H */
