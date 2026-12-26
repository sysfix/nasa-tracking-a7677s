/**
 * @file    hal_gnss.h
 * @brief   HAL - GNSS / GPS Abstraction
 */
#ifndef HAL_GNSS_H
#define HAL_GNSS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Normalized time struct */
typedef struct {
    uint16_t tm_year;
    uint8_t  tm_mon;
    uint8_t  tm_mday;
    uint8_t  tm_hour;
    uint8_t  tm_min;
    uint8_t  tm_sec;
} HalDateTime_t;

/**
 * Callback receiving each raw GNSS URC line (e.g. "+CGNSSINFO: ..."), called from gnss_task.
 * The string is valid only during the call; the application parses it.
 */
typedef void (*HalGnssLineCb_t)(const char *line);

/** Register the GNSS URC line callback. Call before HAL_GNSS_UrcListenerStart. NULL = unregister. */
void HAL_GNSS_SetLineCallback(HalGnssLineCb_t cb);

/** Create gnss_task: power on GNSS, register URC, deliver each line to the registered callback. */
void HAL_GNSS_UrcListenerStart(void);

/**
 * @brief  Select constellation: 1 = GPS+BeiDou+QZSS, 2 = BeiDou, 3 = GPS+QZSS.
 *         If called before HAL_GNSS_UrcListenerStart, applied when GNSS is powered on;
 *         if called while GNSS is running, applied immediately.
 * @return 0 = OK (or remembered for apply at power-on), -1 = invalid value / chip rejected.
 */
int HAL_GNSS_SetMode(int mode);

/** @return constellation mode currently in use (1..3), -1 if GNSS is not powered on */
int HAL_GNSS_GetMode(void);

/**
 * @brief  Chip static-hold mode ($CFGDYN,h02,1,<threshold>): below the speed threshold
 *         the chip holds position, preventing drift while stationary. 0 = off.
 *         UC6228CI does not persist this command, so it must be resent every time GNSS is powered on.
 * @param  cmPerSec speed threshold (cm/s), 0..1000
 * @return 0 = OK / remembered, -1 = invalid value or chip rejected
 */
int HAL_GNSS_SetStaticHold(int cmPerSec);

/**
 * @brief  Request AGPS data download (runs in the background, does not block the caller).
 *         Requires network and a valid system time. Manufacturer recommends no more than
 *         12 times / day: calling more often can hang the system.
 * @return 0 = queued, -1 = GNSS not powered on / download in progress
 */
int HAL_GNSS_AgpsRequest(void);

/**
 * @brief  GNSS supervision: the chip sends a URC every second even without a fix; if no
 *         URC arrives for `sec` seconds, gnss_task powers GNSS off then on. Default 60.
 * @return 0 = OK, -1 = sec < 10
 */
int HAL_GNSS_SetNoUrcRestartSec(int sec);

/** @return seconds since gnss_task last ran its loop (0 = not started); used to watch for a hung task */
uint32_t HAL_GNSS_GetTaskAliveAgeSec(void);

/**
 * @brief  Request GNSS power off (0) / on (1) to save power while sleeping. gnss_task
 *         applies it within 10 seconds; while powered off it does not auto-restart because of
 *         silence. Powering back on reconfigures from scratch (constellation, static hold, URC).
 */
void HAL_GNSS_SetPower(int on);

/** @return 1 = GNSS chip is powered on */
int  HAL_GNSS_IsPowered(void);

/** Result of one LBS (cell-tower) position query */
typedef struct {
    int    ok;         /**< 1 = position available, 0 = error */
    int    errCode;    /**< AT+CLBS ret_code (0 = OK), -1 = API error, -2 = timeout */
    double lat;        /**< decimal degrees */
    double lon;
    int    accM;       /**< accuracy (m) */
} HalLbsResult_t;

/**
 * @brief  Query LBS position (sAPI_LocGet type 1), runs in a dedicated task, does not block
 *         the caller. Requires a data network. Result is retrieved with HAL_LBS_GetResult.
 * @param  timeoutSec maximum wait for the result
 * @return 0 = queued, -1 = query in progress / could not create task
 */
int HAL_LBS_Request(uint32_t timeoutSec);

/** @return 1 = new result available (written to out and cleared), 0 = none yet */
int HAL_LBS_GetResult(HalLbsResult_t *out);

int HAL_GNSS_GetRtc(HalDateTime_t *rtc);
int HAL_GNSS_SetRtc(const HalDateTime_t *rtc);

#ifdef __cplusplus
}
#endif

#endif /* HAL_GNSS_H */
