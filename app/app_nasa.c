/**
 * @file app_nasa.c
 * @brief NASA Tracking application logic
 *
 * Note: This file does NOT #include simcom_api.h / simcom_common.h directly.
 * All hardware interaction goes through the HAL layer.
 */
#include "hal/hal_log.h"
#include "hal/hal_os.h"
#include "hal/hal_gnss.h"
#include "hal/hal_net.h"
#include "hal/hal_gpio.h"
#include "hal/hal_adc.h"
#include "hal/hal_sms.h"
#include "hal/hal_fs.h"
#include "app_config.h"
#include "app_utils.h"
#include "app_gps.h"
#include "app_cfg.h"
#include "app_cmd.h"
#include "app_network.h"
#include "app_backup.h"
#include "drv_en25qh64a.h"
#include "drv_lis3dsh.h"
#include "app_nasa.h"
#include "app_park_rules.h"
#include "app_lxlt_rules.h"
#include "app_fota.h"
#include "app_indication.h"
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

typedef enum {
    STATE_INIT = 1,
    STATE_CONNECT = 2,
    STATE_LOGIN = 3,
    STATE_TRACKING = 4,
    STATE_ERROR_RETRY = 5
} NasaState_t;

static NasaState_t s_nasaState = STATE_INIT;
static uint32_t s_messageIdNum = 1;
static int s_accRaw = -1;         /* 1 = ACC ON, 0 = OFF, -1 = pin not read yet (already converted to active-low in the GPIO task) */
static int s_loginAcked = 0;
static char s_resetReason[16] = "R-0.0";
static char s_loginCode[16] = "0";
static char s_devImei[32] = {0};
static char s_devIccid[32] = {0};
static char s_serverLastPacket[40] = {0};
static uint32_t s_lastWatchdogFeedTick = 0;
static uint32_t s_disconnStartTick = 0;

/* New ICCID reported by the SIM task; the NASA task applies it at the start of NASA_RunStep */
static char         s_pendingIccid[32] = {0};
static volatile int s_simChanged = 0;

/* Park rules and LXLT (continuous driving time) rules */
static ParkState_t s_parkState;
static LxltState_t s_lxltState;

static uint32_t    s_lastTrackingTick = 0;
static int         s_prevAccOn = -1;
static volatile int s_trackingImmediateSend = 0;
static volatile int s_immediateMsgType = 2; /* 2 or 7 */
static volatile int s_requestReplayAll = 0;
static double      s_prevSentHeadingDeg = -1.0;

/* Deep sleep to save the battery (SleepPoll / SleepDeepStep). PWR_SLEEP: Server disconnected,
 * radio off, GNSS off, tasks stopped; nasa_reporter only reads ACC + the accelerometer
 * every SLEEP_POLL_SEC seconds. */
typedef enum { PWR_AWAKE = 0, PWR_SLEEP } PwrState_t;

static volatile PwrState_t s_pwrState = PWR_AWAKE;
static volatile int s_wakeReq = 0;            /* set from another task / GPIO interrupt */
static const char *volatile s_wakeReqReason = "";
static int      s_accWireSeenOn = 0;          /* ACC wire has reported ON at least once since boot */
static uint32_t s_idleStartTick = 0;          /* ACC off + stationary since this tick, 0 = not yet */
static uint32_t s_holdStartTick = 0;          /* awake because of an event since this tick, 0 = not holding */
static uint32_t s_sleepStartTick = 0;
/* Periodic wake while asleep (CFG_GetSleepWakeSec): send 1 message then sleep again */
static int      s_periodicWake = 0;           /* currently in a periodic wake */
static int      s_periodicSent = 0;           /* position message already sent during this wake */
static uint32_t s_periodicTick = 0;           /* tick when the periodic wake started */
static int      s_battLow = 0;
static int      s_battLowCnt = 0;
static uint32_t s_battCheckTick = 0;
/* Shake / motion while asleep (LIS3DSH SM1 -> INT1) */
static int      s_motionWakeOk = 0;           /* sensor + INT1 pin usable */
static volatile int s_motionIrq = 0;          /* set from the INT1 interrupt */
static volatile int s_accIrq = 0;             /* set from the ACC pin interrupt; SleepPoll re-checks the pin level */
static uint32_t s_sleepStatusTick = 0;        /* previous sleep-status log tick */
static int      s_motionCount = 0;            /* interrupt count in the current window */
static uint32_t s_motionWinTick = 0;          /* start of the count window, 0 = no interrupt yet */
static int      s_motionThrMg = 0;            /* threshold of the last load (mg), 0 = not loaded */
static int      s_motionArmed = 0;            /* SleepEnter loaded the shake sensor successfully (MotionPoll trusts INT1 only then) */
/* Tilt while asleep (TiltPoll): gravity vector at sleep entry */
static int32_t  s_tiltRef[3];
static int      s_tiltRefOk = 0;
static int      s_tiltLastDeg10 = -1;         /* last tilt angle x10, -1 = not read yet */
static int      s_sleepAccelFailCnt = 0;      /* while asleep: consecutive I2C errors reading the sensor */
static int  AccelUsable(void);
static void AccelSleepFail(const char *what);
/* Vehicle moving with ACC off (NoAccMovePoll) */
static int      s_naActive = 0;
static uint32_t s_naSpeedTick = 0;            /* speed > threshold continuously since this tick, 0 = not */
static uint32_t s_naStopTick = 0;             /* warning active: stationary since this tick, 0 = not */
static int      s_naRefOk = 0;                /* park location available to measure displacement */
static int      s_naRefFresh = 0;             /* park location taken from a real GNSS fix (not an old position) */
static double   s_naRefLat = 0.0, s_naRefLon = 0.0;
static uint32_t s_naSmsTick = 0;              /* previous warning SMS tick, 0 = none yet */
/* Turn from lateral acceleration (LIS3DSH, TurnPoll): 0 = none, 1 = turn, 2 = sharp turn */
static int      s_turnLevel = 0;
static int      s_turnPending = 0;            /* consecutive seconds the new level differs from the current level */
static int      s_turnLatMg = 0;              /* estimated lateral acceleration from the last measurement */
static float    s_gravEst[3];                 /* estimated gravity vector (mg) */
static int      s_gravOk = 0;
static double   s_turnPrevSpeed = -1.0;       /* GPS speed of the previous fix, used to compute longitudinal acceleration */
static uint32_t s_turnPrevFixTick = 0;
static int      s_turnLongMg = 0;

static int NetworkSendFrame(const char *frame);

static volatile int s_voltSaturated = 0; /* last measurement hit the ADC ceiling */
static volatile int s_voltReadFail  = 0; /* last measurement: every sample was 0 mV */

/**
 * @brief Supply voltage (V) = average of VOLT_ADC_SAMPLES samples on VOLT_ADC_CHANNEL x VOLT_DIVIDER_RATIO.
 * Drop 0 mV samples (read error); if every sample fails, return VOLT_FALLBACK_VOLT. If the ADC
 * is saturated the value is only a minimum (NASA_IsVoltageSaturated() = 1).
 */
float NASA_GetVoltage(void)
{
    uint32_t sum = 0;
    uint32_t mv;
    int n = 0;
    int i;
    int sat;

    for (i = 0; i < VOLT_ADC_SAMPLES; i++) {
        mv = HAL_ADC_ReadMv(VOLT_ADC_CHANNEL);
        if (mv == 0) continue;
        sum += mv;
        n++;
    }
    if (n == 0) {
        if (!s_voltReadFail) {
            HAL_LOG("[VOLT] ADC%d read 0 mV x%d -> use %.1fV", VOLT_ADC_CHANNEL,
                    VOLT_ADC_SAMPLES, (double)VOLT_FALLBACK_VOLT);
        }
        s_voltReadFail = 1;
        s_voltSaturated = 0;
        return VOLT_FALLBACK_VOLT;
    }
    s_voltReadFail = 0;
    mv = sum / (uint32_t)n;

    sat = (mv + VOLT_ADC_SAT_MARGIN_MV >= VOLT_ADC_FULL_SCALE_MV) ? 1 : 0;
    if (sat != s_voltSaturated) {
        HAL_LOG("[VOLT] ADC %s: %lumV (>= %.1fV)", sat ? "saturated" : "back in range",
                (unsigned long)mv, (double)((float)mv * VOLT_DIVIDER_RATIO / 1000.0f));
    }
    s_voltSaturated = sat;
    return ((float)mv * VOLT_DIVIDER_RATIO) / 1000.0f;
}

int NASA_IsVoltageSaturated(void)
{
    return s_voltSaturated;
}

/** Voltage as text for messages, with raw mV of both ADC1 / ADC2 so it is clear which pin
 *  is wired to ADC_VIN: "12.1V(ch1 adc1=399 adc2=12mV)", ">=" when saturated, "?V" on read error.
 *  Calibration: divider ratio = voltage measured with a meter at VIN / (mV / 1000) */
void NASA_FormatVoltage(char *buf, int len)
{
    float v = NASA_GetVoltage();
    uint32_t a1 = HAL_ADC_ReadMv(1);
    uint32_t a2 = HAL_ADC_ReadMv(2);
    if (!buf || len <= 0) return;
    if (s_voltReadFail) {
        (void)snprintf(buf, (size_t)len, "?V(ch%d adc1=%lu adc2=%lumV)", VOLT_ADC_CHANNEL,
                       (unsigned long)a1, (unsigned long)a2);
    } else {
        (void)snprintf(buf, (size_t)len, "%s%.1fV(ch%d adc1=%lu adc2=%lumV)",
                       s_voltSaturated ? ">=" : "", (double)v, VOLT_ADC_CHANNEL,
                       (unsigned long)a1, (unsigned long)a2);
    }
}

static int IsAccOn(void)
{
    int mode = CFG_GetAccMode();
    int bySpeed = GPS_IsMoving();
    int byWire = (s_accRaw > 0) ? 1 : 0; /* s_accRaw is already the logical ON/OFF state */

    if (mode == 0) return bySpeed;
    if (s_accRaw < 0) return bySpeed; /* ACC pin not read yet: use speed */
    if (mode == 2) return (byWire || bySpeed) ? 1 : 0;
    return byWire; /* mode 1: ACC wire only */
}

static uint32_t BuildDeviceStatus(const GpsSnapshot_t *gps, float voltage)
{
    uint32_t st = 0;
    if (EN25_IsReady()) st |= ST_FLASH_OK;
    if (gps && gps->valid) st |= ST_GPS;
    if (IsAccOn()) st |= ST_ACC;
    if (CFG_IsDriverLoggedIn()) st |= ST_DRIVER;
    if (gps && gps->speedKph >= (double)NASA_SPEED_LIMIT_KPH) st |= ST_SPEED_VIOLATION;
    if (s_lxltState.workActive && s_lxltState.lxltCounted4h) st |= ST_LXLT_VIOLATION;
    if (voltage >= NASA_BATTERY_LOW_VOLT) st |= ST_BATTERY_OK;
    return st;
}

/* Checksum as in the old firmware: payload*checksum\r (login uses \r\n) */
static void AppendChecksumAndEnd(char *out, size_t size, const char *payload, int loginStyle)
{
    uint32_t checksum = Buffer_GetChecksum((const uint8_t *)payload, (uint32_t)strlen(payload));
    if (loginStyle) {
        (void)snprintf(out, size, "%s*%lu\r\n", payload, (unsigned long)checksum);
    } else {
        (void)snprintf(out, size, "%s*%lu\r", payload, (unsigned long)checksum);
    }
}

static void BuildLoginFrame(char *out, size_t size, const char *msgId, const char *dateTime)
{
    static char payload[320];
    (void)snprintf(payload, sizeof(payload),
                   "!NASA,1,%s,%s,%s,%s,%s,%s,%s,%s,%s",
                   msgId, dateTime, s_devImei, s_devIccid,
                   CFG_GetPlate(), NASA_HW_CODE, NASA_FW_CODE,
                   s_loginCode, s_resetReason);
    AppendChecksumAndEnd(out, size, payload, 1);
}

static void BuildTrackPayload(char *payload, size_t size, int msgCode,
                              const char *msgId, const char *dateTime,
                              const GpsSnapshot_t *gps, uint8_t csq,
                              uint32_t status, float voltage)
{
    /* Daily accumulated km is a 2-byte variable (uint16_t); each unit is 10 meters (0.01 km) */
    uint32_t odom10mCalc = (uint32_t)(gps->totalKm * 100.0 + 0.5);
    uint16_t totalKm10m = (odom10mCalc > 65535) ? 65535 : (uint16_t)odom10mCalc;

    /* Fuel RS232 / pulse / temperature: not fitted → 0 */
    (void)snprintf(payload, size,
                   "!NASA,%d,%s,%s,%.6f,%.6f,%.0f,%lu,%u,%d,%u,%.0f,%.1f,0,0,0,",
                   msgCode, msgId, dateTime,
                   gps->lat, gps->lon, gps->speedKph,
                   (unsigned long)status, (unsigned)csq, gps->satellites,
                   (unsigned int)totalKm10m, gps->headingDeg, (double)voltage);
}

/**
 * Send an event message (5 / 6). If there is no Server session or the send fails, drop it:
 * messages 5 / 6 are currently not stored in the blind-spot buffer (positions only).
 * To store them again, call Backup_PushText(frame) on the drop branch.
 */
static void SendOrStoreEventFrame(const char *frame)
{
    if (Network_IsConnected() && s_loginAcked && NetworkSendFrame(frame) == 0) {
        s_messageIdNum++;
        return;
    }
    HAL_LOG("[NASA] offline -> event frame dropped (not backed up)");
}

static void NASA_WorkSendEvent(const LxltEvent_t *evt)
{
    static char frame[480];
    char msgIdStr[16] = {0};

    if (!evt || evt->type == LXLT_EVENT_NONE) return;

    frame[0] = '\0';
    (void)snprintf(msgIdStr, sizeof(msgIdStr), "%lu", (unsigned long)s_messageIdNum);
    BuildWorkFramePayload(frame, sizeof(frame), msgIdStr, evt->dateTime, (int)evt->type,
                          CFG_GetDriverName(), CFG_GetDriverLicense(),
                          &s_lxltState, GetTickNow(), (uint32_t)HAL_TICKS_PER_SEC,
                          GPS_GetTotalKm(),
                          evt->endDateTime[0] ? evt->endDateTime : evt->dateTime,
                          evt->lat, evt->lon);
    HAL_LOG("[NASA/Work] type=%d %s", (int)evt->type, frame);
    SendOrStoreEventFrame(frame);
}
    
static void NASA_WorkUpdate(const char *dateTime, double lat, double lon, double speed)
{
    (void)speed;
    (void)lat;
    (void)lon;
    GpsSnapshot_t gps = {0};
    LxltEvent_t evt = {0};
    uint32_t nowTick = GetTickNow();

    GPS_Snapshot(&gps);
    if (LxltRules_Process(&s_lxltState, &gps, GPS_IsMoving(), nowTick,
                          (uint32_t)HAL_TICKS_PER_SEC, dateTime, &evt)) {
        if (evt.type == LXLT_EVENT_SEND_TYPE1) {
            CFG_SetDriver(CFG_GetDriverName(), CFG_GetDriverLicense(), 1);
        } else if (evt.type == LXLT_EVENT_SEND_TYPE3) {
            CFG_SetDriver(CFG_GetDriverName(), CFG_GetDriverLicense(), 0);
        }
        NASA_WorkSendEvent(&evt);
    }
}

/* Self-reset reason saved to NASA_RST_FILE (NASA_SaveResetCause) */
#define RST_FILE_MAGIC 0x52535431u /* "RST1" */
typedef struct {
    uint32_t magic;
    uint32_t cause;      /* RST_CAUSE_* */
    uint32_t uptimeSec;  /* uptime from power-on until reset */
    uint32_t nasaState;  /* NasaState_t at reset */
    uint32_t sleeping;   /* 1 = in deep sleep */
    uint32_t checksum;   /* Buffer_GetChecksum of the fields above */
} RstFile_t;

/**
 * @brief Write the upcoming reset reason to a file (overwrite), so the next boot can report it
 *        to the Server. Callable from any task; no lock (reset path, written only once).
 */
void NASA_SaveResetCause(int cause)
{
    RstFile_t rec;
    HalFile_t fp;

    memset(&rec, 0, sizeof(rec));
    rec.magic = RST_FILE_MAGIC;
    rec.cause = (uint32_t)cause;
    rec.uptimeSec = GetTickNow() / (uint32_t)HAL_TICKS_PER_SEC;
    rec.nasaState = (uint32_t)s_nasaState;
    rec.sleeping = (s_pwrState != PWR_AWAKE) ? 1u : 0u;
    rec.checksum = Buffer_GetChecksum((const uint8_t *)&rec, (uint32_t)offsetof(RstFile_t, checksum));
    fp = HAL_FS_Open(NASA_RST_FILE, "wb");
    if (fp == HAL_FS_INVALID_HANDLE) return;
    (void)HAL_FS_Write(fp, &rec, sizeof(rec));
    HAL_FS_Close(fp);
}

/** Write the reason then software-reset. Every self-reset goes through this function. */
void NASA_SysReset(int cause)
{
    HAL_LOG("[RESET] cause=%d uptime=%lus state=%d -> SysReset", cause,
            (unsigned long)(GetTickNow() / (uint32_t)HAL_TICKS_PER_SEC), (int)s_nasaState);
    NASA_SaveResetCause(cause);
    HAL_OS_TaskSleep(HAL_TICKS_PER_SEC / 2); /* let UART logs drain */
    HAL_OS_SysReset();
}

/** Read and clear the previous self-reset reason. @return RST_CAUSE_*, 0 = none */
static int TakeResetCause(void)
{
    RstFile_t rec;
    HalFile_t fp;
    int n;

    fp = HAL_FS_Open(NASA_RST_FILE, "rb");
    if (fp == HAL_FS_INVALID_HANDLE) return 0;
    memset(&rec, 0, sizeof(rec));
    n = HAL_FS_Read(fp, &rec, sizeof(rec));
    HAL_FS_Close(fp);
    (void)HAL_FS_Delete(NASA_RST_FILE);

    if (n != (int)sizeof(rec) || rec.magic != RST_FILE_MAGIC ||
        rec.checksum != Buffer_GetChecksum((const uint8_t *)&rec, (uint32_t)offsetof(RstFile_t, checksum)) ||
        rec.cause < 60 || rec.cause > 99) {
        return 0;
    }
    HAL_LOG("[BOOT] last self-reset cause=%lu after uptime %lus (state=%lu sleeping=%lu)",
            (unsigned long)rec.cause, (unsigned long)rec.uptimeSec,
            (unsigned long)rec.nasaState, (unsigned long)rec.sleeping);
    return (int)rec.cause;
}

// Detect reset reason
static void DetectResetReason(void)
{
    HalPowerUpReason_t r = HAL_OS_GetPowerUpReason();
    int upRaw = HAL_OS_GetPowerUpRaw();
    int downRaw = HAL_OS_GetPowerDownRaw();
    int cause = TakeResetCause();
    int major;

    if (r == HAL_POWER_UP_SOFTWARE_RESET) {
        major = 3;
    } else if (r == HAL_POWER_UP_RESET_KEY || r == HAL_POWER_UP_POWER_KEY) {
        major = 2;
    } else {
        major = 0;
    }
    if (upRaw < 0 || upRaw > 9) upRaw = 0;
    if (downRaw < 0 || downRaw > 9) downRaw = 0;
    /* Keep the major part as before (the Server already understands R-2 / R-3 / R-0). The part after the dot
     * = PMIC power-up code x 10 + previous power-down code (HAL_OS_GetPowerUpRaw / DownRaw),
     * so Server logs can distinguish: R-2.15 = reset pin + PMIC watchdog,
     * R-2.24 = power re-applied after VSYS undervoltage, R-2.10 / R-2.20 = unknown */
    if (cause != 0) {
        /* Firmware reset itself and wrote the reason: R-3.65 = software watchdog, ... (RST_CAUSE_*) */
        (void)snprintf(s_resetReason, sizeof(s_resetReason), "R-%d.%d", major, cause);
    } else {
        (void)snprintf(s_resetReason, sizeof(s_resetReason), "R-%d.%d%d", major, upRaw, downRaw);
    }
    HAL_LOG("[BOOT] reset reason %s (power-up raw=%d, last power-down raw=%d, cause=%d)",
            s_resetReason, upRaw, downRaw, cause);
}

// Create login code
static void MakeLoginCode(void)
{
    uint32_t t = GetTickNow();
    (void)snprintf(s_loginCode, sizeof(s_loginCode), "%06lu", (unsigned long)(t % 1000000u));
}
/**
 * Reset daily counters (daily km, park count, daily driving time,
 * message sequence number) when the RTC rolls to a new day.
 * cfg->lastMday stores the date as YYYYMMDD; old configuration that only has day-of-month (1..31)
 * is compared by day then converted to the new form (previously only the day was compared, so powering
 * off for exactly 1 month did not reset). If the RTC date goes backward (clock correction), record it and do not reset.
 * A driving session that crosses midnight keeps the distance already driven (message 5).
 */
static void ResetDailyCountersIfNeeded(const HalDateTime_t *rtc)
{
    AppConfig_t *cfg = CFG_Get();
    int today, saved, changed;
    double oldKm;

    if (!rtc || rtc->tm_year < 2020 || rtc->tm_year > 2100 ||
        rtc->tm_mon < 1 || rtc->tm_mon > 12 || rtc->tm_mday < 1 || rtc->tm_mday > 31) return;
    today = (int)rtc->tm_year * 10000 + (int)rtc->tm_mon * 100 + (int)rtc->tm_mday;
    saved = cfg->lastMday;
    if (saved == today) return;
    if (saved == 0 || (saved <= 31 && saved == (int)rtc->tm_mday)) {
        cfg->lastMday = today; /* first time / converting from the old form: same day, do not reset */
        CFG_Save();
        return;
    }
    changed = (saved <= 31) ? 1 : (today > saved);
    if (!changed) {
        HAL_LOG("[DAY] RTC date went back %d -> %d: keep daily counters", saved, today);
        cfg->lastMday = today;
        CFG_Save();
        return;
    }
    oldKm = GPS_GetTotalKm();
    HAL_LOG("[DAY] new day %d -> %d: km %.3f -> 0, msgId -> 1, park / drive counters reset%s",
            saved, today, oldKm, s_lxltState.workActive ? " (drive session kept)" : "");
    GPS_ResetOdometer();
    ParkRules_ResetDailyCount(&s_parkState);
    LxltRules_ResetDailyCount(&s_lxltState, oldKm);
    s_messageIdNum = 1;
    cfg->operateDays++;
    cfg->lastMday = today;
    CFG_Save();
}

/** 1 when the RTC date can be trusted: GNSS or Server time has been available since boot,
 *  or the device has been running long enough (day rollover must still happen without network / GNSS) */
static int s_rtcServerTimeOk = 0;
static int RtcDateTrusted(void)
{
    char buf[24];

    if (s_rtcServerTimeOk) return 1;
    if (GPS_FormatLocalDateTime(buf, sizeof(buf))) return 1;
    return (GetTickNow() / (uint32_t)HAL_TICKS_PER_SEC) >= (uint32_t)DAY_RTC_TRUST_UPTIME_SEC;
}

/** Every awake loop, every state (including before a Server session): on a day change
 *  reset immediately, before storing a blind-spot record / logging in / sending the new day's messages */
static void DailyRolloverPoll(void)
{
    HalDateTime_t rtc;

    if (!RtcDateTrusted()) return;
    memset(&rtc, 0, sizeof(rtc));
    if (HAL_GNSS_GetRtc(&rtc) != 0) return;
    ResetDailyCountersIfNeeded(&rtc);
}
// Send network frame
static int NetworkSendFrame(const char *frame)
{
    int ret = Network_Send(frame, (uint32_t)strlen(frame));
    return (ret > 0) ? 0 : -1;
}

// Send park event
static void NASA_ParkSendEvent(const ParkEvent_t *evt)
{
    static char frame[400];
    char msgIdStr[16] = {0};

    if (!evt || evt->type == PARK_EVENT_NONE) return;

    (void)snprintf(msgIdStr, sizeof(msgIdStr), "%lu", (unsigned long)s_messageIdNum);
    BuildParkingFramePayload(frame, sizeof(frame), msgIdStr, evt->dateTime, (int)evt->type,
                              (evt->type == PARK_EVENT_SEND_TYPE1) ? "" : evt->dateTime,
                              CFG_GetDriverName(), CFG_GetDriverLicense(),
                              s_parkState.parkStartDateTime, evt->lat, evt->lon,
                              evt->stopSec, evt->dailyCount);
    HAL_LOG("[NASA/Park] type=%d %s", (int)evt->type, frame);
    SendOrStoreEventFrame(frame);
}

static void NASA_ParkUpdate(const char *dateTime, double lat, double lon, double speed)
{
    (void)speed;
    (void)lat;
    (void)lon;
    GpsSnapshot_t gps = {0};
    ParkEvent_t evt = {0};
    uint32_t nowTick = GetTickNow();

    GPS_Snapshot(&gps);
    /* Deep sleep does not run park rules; keep the flag so 6-2 is not sent while entering sleep */
    s_parkState.holdPeriodic = NASA_IsSleeping();
    if (ParkRules_Process(&s_parkState, &gps, GPS_IsParked(), GPS_IsMoving(),
                          nowTick, (uint32_t)HAL_TICKS_PER_SEC,
                          CFG_GetParkConfirmSec(), dateTime, &evt)) {
        if (evt.type == PARK_EVENT_SEND_TYPE3) {
            s_trackingImmediateSend = 1;
            s_immediateMsgType = 2;
        }
        NASA_ParkSendEvent(&evt);
    }
}

// speed change
/** Moving send period by turn level (0 = normal, 1 = turn, 2 = sharp turn) */
static int TurnPeriodSec(int level)
{
    int turnPeriod;

    if (level >= 2) return HEADING_PERIOD_SHARP_SEC;
    if (level <= 0) return CFG_GetPeriodMoving();
    turnPeriod = (int)((double)CFG_GetPeriodMoving() * HEADING_PERIOD_TURN_FACTOR);
    if (turnPeriod < TRACKING_PERIOD_MIN_SEC) turnPeriod = TRACKING_PERIOD_MIN_SEC;
    return turnPeriod;
}

static int GetAdaptivePeriodSec(double speedKph, double headingDeg)
{
    if (speedKph < HEADING_MIN_SPEED_KPH) return CFG_GetPeriodMoving();
    /* Lateral acceleration confirms a turn: shorten immediately, do not wait for GPS heading to change enough */
    if (s_turnLevel >= 2) return TurnPeriodSec(2);

    if (s_prevSentHeadingDeg >= 0.0) {
        double delta = headingDeg - s_prevSentHeadingDeg;
        if (delta > 180.0) delta -= 360.0;
        if (delta < -180.0) delta += 360.0;
        if (delta < 0.0) delta = -delta;

        if (delta >= HEADING_THRESHOLD_SHARP_DEG) return TurnPeriodSec(2);
        if (delta >= HEADING_THRESHOLD_TURN_DEG) return TurnPeriodSec(1);
    }
    return TurnPeriodSec(s_turnLevel);
}
// Fill backup record from GPS
static void FillBackupFromGps(BackupRecord_t *rec, const GpsSnapshot_t *gps,
                              const char *dateTime, uint8_t csq, uint32_t status, float voltage)
{
    char dtFixed[40];
    memset(rec, 0, sizeof(*rec));
    if (dateTime == NULL || dateTime[0] == '\0' ||
        strncmp(dateTime, "0000-00-00", 10) == 0) {
        BuildDateTimeAutoFallback(dtFixed, sizeof(dtFixed));
        dateTime = dtFixed;
    }
    strncpy(rec->datetime, dateTime, sizeof(rec->datetime) - 1);
    rec->lat = gps->lat;
    rec->lon = gps->lon;
    rec->speedKph = gps->speedKph;
    rec->deviceStatus = status;
    rec->csq = csq;
    rec->sats = gps->satellites;
    rec->totalKm = gps->totalKm;
    rec->headingDeg = gps->headingDeg;
    rec->voltage = voltage;
}

/**
 * A blind-spot record is useful only if it can be placed on a timeline and on a map:
 * it needs a valid time and a GPS position at some point.
 */
static int BackupRecordUsable(const BackupRecord_t *rec)
{
    if (rec->datetime[0] == '\0' || strncmp(rec->datetime, "0000-00-00", 10) == 0) return 0;
    if (rec->lat == 0.0 && rec->lon == 0.0) return 0;
    return 1;
}

static void PushBackupIfUsable(const BackupRecord_t *rec)
{
    if (BackupRecordUsable(rec)) {
        Backup_Push(rec);
    } else {
        HAL_LOG("[Backup] skip record without valid time/position (dt=%s)", rec->datetime);
    }
}

// Send track or backup data
static int SendTrackOrBackup(int msgCode, const char *dateTime, uint8_t csq)
{
    static char frame[360];
    static char payload[320];
    char msgId[16] = {0};
    GpsSnapshot_t gps = {0};
    float voltage = NASA_GetVoltage();
    uint32_t status;
    BackupRecord_t bak;

    GPS_Snapshot(&gps);
    status = BuildDeviceStatus(&gps, voltage);
    (void)snprintf(msgId, sizeof(msgId), "%lu", (unsigned long)s_messageIdNum);
    BuildTrackPayload(payload, sizeof(payload), msgCode, msgId, dateTime, &gps, csq, status, voltage);
    AppendChecksumAndEnd(frame, sizeof(frame), payload, 0);

    FillBackupFromGps(&bak, &gps, dateTime, csq, status, voltage);

    if (!Network_IsConnected() || !s_loginAcked) {
        PushBackupIfUsable(&bak);
        s_lastTrackingTick = GetTickNow();
        s_prevSentHeadingDeg = gps.headingDeg;
        return -1;
    }

    HAL_LOG("[NASA] msg=%d %s", msgCode, frame);
    if (NetworkSendFrame(frame) < 0) {
        PushBackupIfUsable(&bak);
        s_lastTrackingTick = GetTickNow();
        s_prevSentHeadingDeg = gps.headingDeg;
        return -1;
    }
    s_prevSentHeadingDeg = gps.headingDeg;
    s_messageIdNum++;
    if (s_periodicWake) s_periodicSent = 1;
    return 0;
}

// Replay messages
static int ReplayOneBackup(void)
{
    BackupRecord_t rec;
    char frame[360] = {0};
    char payload[320] = {0};
    char msgId[16] = {0};
    GpsSnapshot_t gps;

    /* Peek first — CommitPop only after a successful TCP send. */
    if (!Backup_Peek(&rec)) return 0;

    /* Event messages 5 / 6 stored while offline: resend the packed frame as-is */
    if (rec.used == BACKUP_KIND_TEXT) {
        static char text[BACKUP_TEXT_MAX + 1];
        int slots = 0;
        int r = Backup_PeekText(text, sizeof(text), &slots);

        if (r < 0) return -1;
        if (r == 1) {
            HAL_LOG("[NASA/Replay] %s", text);
            if (NetworkSendFrame(text) < 0) return -1;
        } else {
            HAL_LOG("[NASA/Replay] drop broken event frame (%d slot)", slots);
        }
        Backup_CommitPopN(slots);
        return 1;
    }

    /* Old record without valid time / position: drop it, do not assign the current time */
    if (!BackupRecordUsable(&rec)) {
        HAL_LOG("[NASA/Replay] drop record without valid time/position (dt=%.19s)", rec.datetime);
        Backup_CommitPop();
        return 1;
    }

    memset(&gps, 0, sizeof(gps));
    gps.lat = rec.lat;
    gps.lon = rec.lon;
    gps.speedKph = rec.speedKph;
    gps.satellites = rec.sats;
    gps.totalKm = rec.totalKm;
    gps.headingDeg = rec.headingDeg;
    gps.valid = (rec.lat != 0.0 || rec.lon != 0.0);

    (void)snprintf(msgId, sizeof(msgId), "%lu", (unsigned long)s_messageIdNum);
    BuildTrackPayload(payload, sizeof(payload), 7, msgId, rec.datetime, &gps,
                      rec.csq, rec.deviceStatus, rec.voltage);
    AppendChecksumAndEnd(frame, sizeof(frame), payload, 0);

    HAL_LOG("[NASA/Replay] %s", frame);
    if (NetworkSendFrame(frame) < 0) {
        return -1; /* keep the queue unchanged, retry later */
    }
    Backup_CommitPop();
    s_messageIdNum++;
    return 1;
}
// Replay data string
static void ReplayBurst(void)
{
    int i;
    for (i = 0; i < NASA_BACKUP_REPLAY_BURST; i++) {
        int r = ReplayOneBackup();
        if (r <= 0) break;
    }
    Backup_Flush();
}
// Handle data string received from the server
void NASA_OnServerProtocolLine(const char *line)
{
    if (!line) return;
    if (strncmp(line, "!NASA,1,", 8) == 0) {
        char tmp[128];
        char *fields[6];
        int n = 0;
        char *p;
        strncpy(tmp, line, sizeof(tmp) - 1);
        tmp[sizeof(tmp) - 1] = '\0';
        p = tmp;
        while (n < 6) {
            fields[n++] = p;
            p = strchr(p, ',');
            if (!p) break;
            *p++ = '\0';
        }
        if (n >= 4) {
            strncpy(s_serverLastPacket, fields[3], sizeof(s_serverLastPacket) - 1);
            s_serverLastPacket[sizeof(s_serverLastPacket) - 1] = '\0';
        }
        if (n >= 3) {
            /* ACK: !NASA,1,<Server time>,<last packet>,... Server time (Vietnam time)
             * sets / corrects the RTC: after power loss the RTC may have no time or the modem
             * may have set it wrong (18/11 log was +1 hour off) before a GNSS fix is available to correct it */
            HalDateTime_t srv;
            if (UTIL_ParseDateTime(fields[2], &srv) == 0) {
                (void)UTIL_CorrectRtc(&srv, "server");
                s_rtcServerTimeOk = 1;
            }
        }
        s_loginAcked = 1;
        HAL_LOG("[NASA] Login ACK OK lastPacket=%s", s_serverLastPacket);
    } else {
        HAL_LOG("[NASA] Unhandled protocol line: %s", line);
    }
}
/* ============================ Deep sleep to save the battery ============================ */

static uint32_t NonZeroTick(uint32_t t)
{
    return (t != 0) ? t : 1;
}

static uint32_t SecToTicks(uint32_t sec)
{
    return sec * (uint32_t)HAL_TICKS_PER_SEC;
}

int NASA_IsSleeping(void)
{
    return (s_pwrState != PWR_AWAKE) ? 1 : 0;
}

/* Callable from a GPIO interrupt: only writes 2 variables */
void NASA_WakeRequest(const char *reason)
{
    s_wakeReqReason = reason ? reason : "?";
    s_wakeReq = 1;
}

/* Falling-edge interrupt on the ACC pin: ACC may not actually be on (noise / another wake event
 * of the module); SleepPoll re-reads the pin level before waking */
void NASA_AccIrq(void)
{
    s_accIrq = 1;
}

/** Report period when ACC is off (no reports during deep sleep) */
static int StoppedPeriodSec(void)
{
    return CFG_GetPeriodStopped();
}

/** Weak battery: measure when ACC is off, every 10 s, confirm several times in a row, with hysteresis when recovered */
static void SleepCheckBattery(void)
{
    uint32_t now = GetTickNow();
    float v;

    if (SLEEP_LOW_BATT_VOLT <= 0.0f) return;
    if (IsAccOn()) {
        s_battLowCnt = 0;
        return;
    }
    if (s_battCheckTick != 0 && (now - s_battCheckTick) < SecToTicks(10)) return;
    s_battCheckTick = NonZeroTick(now);

    v = NASA_GetVoltage();
    if (!s_battLow) {
        if (v < SLEEP_LOW_BATT_VOLT) {
            if (++s_battLowCnt >= SLEEP_LOW_BATT_CONFIRM) {
                s_battLow = 1;
                HAL_LOG("[SLEEP] battery low %.1fV < %.1fV -> sleep after %ds",
                        (double)v, (double)SLEEP_LOW_BATT_VOLT, SLEEP_LOW_BATT_DELAY_SEC);
            }
        } else {
            s_battLowCnt = 0;
        }
    } else if (v >= SLEEP_LOW_BATT_VOLT + SLEEP_LOW_BATT_HYST_VOLT) {
        s_battLow = 0;
        s_battLowCnt = 0;
        HAL_LOG("[SLEEP] battery ok again %.1fV", (double)v);
    }
}

/** @return NULL if sleep is allowed, otherwise the reason sleep is blocked / the device must stay awake */
static const char *SleepBlockReason(void)
{
    int mode = CFG_GetAccMode();

    if (!CFG_GetSleepEnabled()) return "sleep disabled";
    if (!CFG_IsDeviceEnabled()) return "device disabled";
    /* If the ACC wire cannot be trusted, nothing can wake the device when the vehicle moves */
    if (s_accRaw < 0 || mode == 0 || (mode == 2 && !s_accWireSeenOn)) return "no ACC wire";
    /* While asleep gpio_status does not debounce ACC (s_accRaw is stale): SleepPoll reads the pin directly */
    if (s_pwrState == PWR_AWAKE) {
        if (IsAccOn()) return "ACC on";
        if (GPS_IsMoving()) return "moving";
        if (s_naActive) return "moving without ACC";
        if (FOTA_IsBusy()) return "FOTA";
    }
    return NULL;
}

/* Interrupt context: only set the flag; SleepPoll reads OUTS1 to clear the interrupt */
static void MotionIsr(void)
{
    s_motionIrq = 1;
}

/** While asleep: handle a motion interrupt; @return 1 if wake conditions are met */
static int MotionPoll(uint32_t now)
{
    int outs;

    if (!s_motionArmed || !CFG_GetMotionWakeEnabled() || !CFG_GetAccelEnabled()) return 0;
    /* Pin cannot wake the module: the latched interrupt (low level) is still visible every loop */
    if (!s_motionIrq && HAL_GPIO_Read(LIS3DSH_INT1_PIN) != 0) return 0;
    s_motionIrq = 0;
    outs = LIS3DSH_MotionClear();
    if (outs < 0) {
        /* Cannot read OUTS: do not trust INT1 (a pin stuck low would cause continuous false wakes) */
        AccelSleepFail("motion clear");
        (void)HAL_OS_SystemSleepEnable(1);
        return 0;
    }
    s_sleepAccelFailCnt = 0;
    if (s_motionWinTick == 0 || (now - s_motionWinTick) >= SecToTicks((uint32_t)CFG_GetMotionWindowSec())) {
        s_motionWinTick = NonZeroTick(now);
        s_motionCount = 0;
    }
    s_motionCount++;
    HAL_LOG("[SLEEP] motion #%d/%d in %ds window (OUTS=0x%02X)",
            s_motionCount, CFG_GetMotionEvents(), CFG_GetMotionWindowSec(), outs & 0xFF);
    if (s_motionCount >= CFG_GetMotionEvents()) return 1;
    /* The wake interrupt already disabled system sleep: if not enough, allow sleep again */
    (void)HAL_OS_SystemSleepEnable(1);
    return 0;
}

/** Angle (degrees) between 2 gravity vectors; -1 if this is not static gravity (shaking / rocking) */
static double TiltDeg(const int32_t a[3], const int32_t b[3])
{
    double na = sqrt((double)a[0] * a[0] + (double)a[1] * a[1] + (double)a[2] * a[2]);
    double nb = sqrt((double)b[0] * b[0] + (double)b[1] * b[1] + (double)b[2] * b[2]);
    double c;

    if (na < 700.0 || na > 1300.0 || nb < 700.0 || nb > 1300.0) return -1.0;
    c = ((double)a[0] * b[0] + (double)a[1] * b[1] + (double)a[2] * b[2]) / (na * nb);
    if (c > 1.0) c = 1.0;
    if (c < -1.0) c = -1.0;
    return acos(c) * 57.29578;
}

/** On sleep entry: store the gravity vector as the tilt reference */
static void TiltArm(void)
{
    s_tiltRefOk = 0;
    s_tiltLastDeg10 = -1;
    if (MOTION_TILT_DEG <= 0 || !AccelUsable() || !CFG_GetMotionWakeEnabled()) return;
    if (LIS3DSH_ReadGravity(s_tiltRef, MOTION_TILT_SAMPLES * 2) != 0 ||
        TiltDeg(s_tiltRef, s_tiltRef) < 0.0) {
        HAL_LOG("[SLEEP] tilt reference read fail -> tilt wake off");
        return;
    }
    s_tiltRefOk = 1;
    HAL_LOG("[SLEEP] tilt armed: g=(%ld,%ld,%ld) wake if > %d deg",
            (long)s_tiltRef[0], (long)s_tiltRef[1], (long)s_tiltRef[2], MOTION_TILT_DEG);
}

/** While asleep: tilt angle versus sleep entry; @return 1 if over threshold on 2 reads 1 s apart */
static int TiltPoll(void)
{
    int32_t g[3];
    double deg, deg2;

    if (!s_tiltRefOk || !CFG_GetMotionWakeEnabled() || !CFG_GetAccelEnabled()) return 0;
    if (LIS3DSH_ReadGravity(g, MOTION_TILT_SAMPLES) != 0) {
        AccelSleepFail("tilt read");
        return 0;
    }
    s_sleepAccelFailCnt = 0;
    deg = TiltDeg(s_tiltRef, g);
    if (deg < 0.0) return 0; /* currently shaking: leave it to the shake sensor */
    s_tiltLastDeg10 = (int)(deg * 10.0 + 0.5);
    if (deg < (double)MOTION_TILT_DEG) return 0;

    HAL_OS_TaskSleep(HAL_TICKS_PER_SEC);
    if (LIS3DSH_ReadGravity(g, MOTION_TILT_SAMPLES) != 0) return 0;
    deg2 = TiltDeg(s_tiltRef, g);
    if (deg2 < (double)MOTION_TILT_DEG) {
        HAL_LOG("[SLEEP] tilt %.1f deg then %.1f deg -> transient, ignore", deg, deg2);
        return 0;
    }
    HAL_LOG("[SLEEP] tilt %.1f / %.1f deg > %d deg: g=(%ld,%ld,%ld) ref=(%ld,%ld,%ld)",
            deg, deg2, MOTION_TILT_DEG, (long)g[0], (long)g[1], (long)g[2],
            (long)s_tiltRef[0], (long)s_tiltRef[1], (long)s_tiltRef[2]);
    return 1;
}

/** No Server session at sleep entry: store the last position in the blind-spot buffer */
static void SleepStoreReport(void)
{
    char dtBuf[40] = {0};
    GpsSnapshot_t gps = {0};
    uint8_t csq = 0;
    float voltage = NASA_GetVoltage();
    BackupRecord_t bak;

    GPS_Snapshot(&gps);
    BuildDateTimeAutoFallback(dtBuf, sizeof(dtBuf));
    HAL_NET_GetCsq(&csq);
    FillBackupFromGps(&bak, &gps, dtBuf, csq, BuildDeviceStatus(&gps, voltage), voltage);
    HAL_LOG("[SLEEP] no server -> store last position to backup");
    PushBackupIfUsable(&bak);
}

/**
 * Enter deep sleep: send the last message, disconnect the Server, turn radio / GNSS off, load the shake sensor,
 * allow module sleep. From here NASA_RunStep only runs SleepDeepStep.
 * lastReport = 0: a periodic wake already sent the message, do not send another.
 */
static void SleepEnter(uint32_t idleSec, int lastReport)
{
    HAL_LOG("[SLEEP] enter%s: ACC off & still %lus, V=%.1f%s, server=%d -> %sserver off, radio off, GNSS off, tasks idle",
            s_periodicWake ? " (after periodic wake)" : "",
            (unsigned long)idleSec, (double)NASA_GetVoltage(), s_battLow ? " (low)" : "",
            NASA_IsSessionActive(), lastReport ? "last report, " : "");
    s_periodicWake = 0;
    s_periodicSent = 0;

    /* Last position message before sleep */
    if (!lastReport) {
        /* periodic wake: message already sent after login */
    } else if (NASA_IsSessionActive()) {
        char dtBuf[40] = {0};
        uint8_t csq = 0;
        BuildDateTimeAutoFallback(dtBuf, sizeof(dtBuf));
        HAL_NET_GetCsq(&csq);
        if (SendTrackOrBackup(2, dtBuf, csq) == 0) {
            HAL_LOG("[SLEEP] last report sent");
            HAL_OS_TaskSleep(HAL_TICKS_PER_SEC); /* let TCP finish sending before close */
        }
    } else {
        SleepStoreReport();
    }
    Backup_Flush();
    CFG_FlushDirty();

    Network_Disconnect();
    s_loginAcked = 0;
    s_nasaState = STATE_INIT; /* on wake, activate PDP, connect, log in again */
    if (HAL_NET_SetFlightMode(1) != 0) HAL_LOG("[SLEEP] radio off (CFUN=4) fail");
    HAL_GNSS_SetPower(0);

    s_sleepStartTick = NonZeroTick(GetTickNow());
    s_sleepStatusTick = s_sleepStartTick;
    s_motionCount = 0;
    s_motionWinTick = 0;
    s_motionArmed = 0;
    s_sleepAccelFailCnt = 0;
    if (CFG_GetAccelEnabled() && CFG_GetMotionWakeEnabled() && !AccelUsable()) {
        HAL_LOG("[SLEEP] accel %s -> motion / tilt wake off, ACC wake only", NASA_AccelStateName());
    } else if (s_motionWakeOk && CFG_GetMotionWakeEnabled() && AccelUsable()) {
        if (LIS3DSH_MotionArm(CFG_GetMotionDeltaMg(), &s_motionThrMg) == 0) {
            s_motionArmed = 1;
        } else {
            HAL_LOG("[SLEEP] motion wake arm failed, ACC / tilt wake only");
        }
    }
    TiltArm();
    /* SM2 self-check during load intentionally raises INT1: clear the flag after load */
    s_accIrq = 0;
    s_motionIrq = 0;
    s_pwrState = PWR_SLEEP;
    UTIL_SetLowPower(1);
    if (HAL_OS_UsbConnected()) {
        HAL_LOG("[SLEEP] USB connected: module stays in full power until USB is unplugged");
    }
    (void)HAL_OS_SystemSleepEnable(1);
}

static void SleepExit(const char *reason)
{
    uint32_t now = GetTickNow();

    HAL_LOG("[SLEEP] exit: %s after %lus asleep, V=%.1f -> radio on, GNSS on, tasks resume",
            reason, (unsigned long)((now - s_sleepStartTick) / HAL_TICKS_PER_SEC),
            (double)NASA_GetVoltage());
    s_pwrState = PWR_AWAKE;
    UTIL_SetLowPower(0);
    (void)HAL_OS_SystemSleepEnable(0);
    if (s_motionWakeOk) (void)LIS3DSH_MotionDisarm();
    s_motionArmed = 0;
    s_tiltRefOk = 0;
    if (HAL_NET_SetFlightMode(0) != 0) HAL_LOG("[SLEEP] radio on (CFUN=1) fail");
    HAL_GNSS_SetPower(1);
    INDICATION_Wake(); /* gpio_status resumes immediately: ACC debounce, LEDs, feed watchdog */
    s_holdStartTick = NonZeroTick(now);
    /* 15-minute disconnect (CheckNetworkDisconnTimeout) restarts from wake */
    s_disconnStartTick = 0;
    s_nasaState = STATE_INIT;
    s_trackingImmediateSend = 1;
    s_immediateMsgType = 2;
}

/**
 * Called every nasa_reporter loop: while awake, decide whether to enter sleep; while asleep,
 * only check the ACC pin and accelerometer to wake.
 */
static void SleepPoll(void)
{
    uint32_t now = GetTickNow();
    const char *block;
    const char *wakeReason = s_wakeReqReason;
    int wakeReq = s_wakeReq;
    int accIrq = s_accIrq;

    if (wakeReq) s_wakeReq = 0;
    if (accIrq) s_accIrq = 0;

    if (s_pwrState == PWR_AWAKE) {
        uint32_t idleSec;
        int delaySec;

        SleepCheckBattery();
        block = SleepBlockReason();
        if (s_periodicWake) {
            int done;

            if (block || wakeReq) {
                /* ACC on / vehicle moving / FOTA / Server or SMS command: stay fully awake as usual */
                HAL_LOG("[SLEEP] periodic wake -> full wake: %s", block ? block : wakeReason);
                s_periodicWake = 0;
                s_periodicSent = 0;
            } else {
                /* Message sent and blind-spot buffer fully replayed, or time expired: sleep again */
                done = s_periodicSent && Backup_Count() == 0;
                if (!done && (now - s_periodicTick) < SecToTicks(SLEEP_PERIODIC_AWAKE_MAX_SEC)) return;
                if (!done) HAL_LOG("[SLEEP] periodic wake: no report after %ds (server=%d) -> sleep again",
                                   SLEEP_PERIODIC_AWAKE_MAX_SEC, NASA_IsSessionActive());
                SleepEnter((s_idleStartTick != 0) ? (now - s_idleStartTick) / HAL_TICKS_PER_SEC : 0,
                           !s_periodicSent);
                return;
            }
        }
        if (wakeReq) s_holdStartTick = NonZeroTick(now); /* SMS / command while awake: postpone sleep */
        if (block) {
            s_idleStartTick = 0;
            return;
        }
        if (s_idleStartTick == 0) {
            s_idleStartTick = NonZeroTick(now);
            HAL_LOG("[SLEEP] ACC off & still: sleep after %ds", s_battLow ?
                    SLEEP_LOW_BATT_DELAY_SEC : CFG_GetSleepDelaySec());
            return;
        }
        if (s_holdStartTick != 0) {
            if ((now - s_holdStartTick) < SecToTicks(SLEEP_EVENT_HOLD_SEC)) return;
            s_holdStartTick = 0;
        }
        idleSec = (now - s_idleStartTick) / HAL_TICKS_PER_SEC;
        delaySec = CFG_GetSleepDelaySec();
        if (s_battLow && delaySec > SLEEP_LOW_BATT_DELAY_SEC) delaySec = SLEEP_LOW_BATT_DELAY_SEC;
        if (idleSec < (uint32_t)delaySec) return;
        /* Session active and blind-spot records remain: replay them all before sleeping */
        if (NASA_IsSessionActive() && Backup_Count() > 0) return;
        SleepEnter(idleSec, 1);
        return;
    }

    /* While asleep: only ACC and the accelerometer wake the device (radio is off so there is no SMS /
     * Server command); a configuration change also wakes it */
    block = SleepBlockReason();
    if (block) {
        SleepExit(block);
        return;
    }
    if (wakeReq) {
        SleepExit(wakeReason);
        return;
    }
    /* gpio_status is waiting so it does not debounce ACC: read the pin directly (active-low), read
     * again after 100 ms to be sure; the interrupt only wakes earlier */
    if (HAL_GPIO_Read(GPIO_ACC_IN) == 0) {
        HAL_OS_TaskSleep(SLEEP_ACC_CONFIRM_TICKS);
        if (HAL_GPIO_Read(GPIO_ACC_IN) == 0) {
            SleepExit(accIrq ? "ACC interrupt" : "ACC pin");
            return;
        }
    }
    if (accIrq) {
        HAL_LOG("[SLEEP] ACC interrupt but pin %d high (ACC off) -> ignore, usb=%d",
                GPIO_ACC_IN, HAL_OS_UsbConnected());
        /* The wake interrupt already disabled system sleep: allow sleep again */
        (void)HAL_OS_SystemSleepEnable(1);
    }
    if (MotionPoll(now)) {
        s_idleStartTick = NonZeroTick(now); /* restart the sleep wait timer */
        SleepExit("motion");
        return;
    }
    if (TiltPoll()) {
        s_idleStartTick = NonZeroTick(GetTickNow());
        SleepExit("tilt");
        return;
    }
    /* Periodic wake: radio on, connect, send 1 message (SleepExit requests an immediate send) then sleep again */
    if (CFG_GetSleepWakeSec() > 0 &&
        (now - s_sleepStartTick) >= SecToTicks((uint32_t)CFG_GetSleepWakeSec())) {
        SleepExit("periodic");
        s_periodicWake = 1;
        s_periodicSent = 0;
        s_periodicTick = NonZeroTick(GetTickNow());
        s_holdStartTick = 0; /* sleep again as soon as the send finishes, do not hold SLEEP_EVENT_HOLD_SEC */
        return;
    }
    if (SLEEP_STATUS_LOG_SEC > 0 &&
        (now - s_sleepStatusTick) >= SecToTicks(SLEEP_STATUS_LOG_SEC)) {
        s_sleepStatusTick = NonZeroTick(now);
        HAL_LOG("[SLEEP] asleep %lus: sleep flag=%d usb=%d V=%.1f tilt=%d.%d deg",
                (unsigned long)((now - s_sleepStartTick) / HAL_TICKS_PER_SEC),
                HAL_OS_SystemSleepIsEnabled(), HAL_OS_UsbConnected(), (double)NASA_GetVoltage(),
                (s_tiltLastDeg10 < 0) ? -1 : s_tiltLastDeg10 / 10,
                (s_tiltLastDeg10 < 0) ? 0 : s_tiltLastDeg10 % 10);
    }
}

/**
 * One nasa_reporter loop during deep sleep: idle SLEEP_POLL_SEC seconds then check ACC /
 * the sensor. gpio_status is waiting, so this task feeds the software and hardware
 * watchdogs itself (16 s); gpio_status still wakes every SLEEP_IDLE_TASK_SEC seconds to watch for this task hanging.
 */
static void SleepDeepStep(void)
{
    NASA_FeedWatchdog();
#if HW_WDT_ENABLE
    HAL_OS_HwWatchdogFeed();
#endif
    HAL_OS_TaskSleep(SecToTicks(SLEEP_POLL_SEC));
    NASA_FeedWatchdog();
#if HW_WDT_ENABLE
    HAL_OS_HwWatchdogFeed();
#endif
    SleepPoll();
}

/**
 * Sample when there is no Server session (reconnecting / waiting for ACK / waiting to retry):
 * run park/stop + driving rules and store positions in the blind-spot buffer on the
 * same period, so the journey has no hole while the network is down.
 */
static void OfflineSample(void)
{
    char dtBuf[40] = {0};
    GpsSnapshot_t gps = {0};
    uint8_t csq = 0;
    float voltage;
    uint32_t status;
    BackupRecord_t bak;

    GPS_Snapshot(&gps);
    BuildDateTimeAutoFallback(dtBuf, sizeof(dtBuf));
    NASA_ParkUpdate(dtBuf, gps.lat, gps.lon, gps.speedKph);
    NASA_WorkUpdate(dtBuf, gps.lat, gps.lon, gps.speedKph);

    /* While asleep: do not read CSQ / store blind-spot records (last position was stored at sleep entry) */
    if (NASA_IsSleeping()) return;

    voltage = NASA_GetVoltage();
    status = BuildDeviceStatus(&gps, voltage);
    HAL_NET_GetCsq(&csq);
    FillBackupFromGps(&bak, &gps, dtBuf, csq, status, voltage);

    /* Same period as live sending (by ACC + turn angle), so point density
     * in the blind-spot buffer matches the online case. */
    {
        uint32_t nowTick = GetTickNow();
        int periodSec = (IsAccOn() || s_naActive) ? GetAdaptivePeriodSec(gps.speedKph, gps.headingDeg)
                                                  : StoppedPeriodSec();

        if (s_lastTrackingTick == 0) {
            /* Just booted: only set the mark, do not store extra records when the connection is normal */
            s_lastTrackingTick = (nowTick != 0) ? nowTick : 1;
        } else if ((nowTick - s_lastTrackingTick) >= (uint32_t)periodSec * (uint32_t)HAL_TICKS_PER_SEC) {
            PushBackupIfUsable(&bak);
            s_lastTrackingTick = nowTick;
            s_prevSentHeadingDeg = gps.headingDeg;
        }
    }
}

// Handle initial state
static NasaState_t Handle_StateInit(int pdp_id)
{
    int ret;

    if (!CFG_IsDeviceEnabled()) {
        HAL_LOG("[NASA] Device disabled (cmd38), sleeping...");
        HAL_OS_TaskSleep(10 * HAL_TICKS_PER_SEC);
        return STATE_INIT;
    }
    ret = Network_ActivatePdp(pdp_id);
    OfflineSample();
    if (ret == 0) {
        TriggerNtpSyncIfNeeded();
        return STATE_CONNECT;
    }
    return STATE_ERROR_RETRY;
}

// Handle connect state
static NasaState_t Handle_StateConnect(void)
{
    int ret = Network_Connect(CFG_GetServerHost(), CFG_GetServerPort());

    OfflineSample();
    return (ret == 0) ? STATE_LOGIN : STATE_ERROR_RETRY;
}
// Handle login state
static NasaState_t Handle_StateLogin(void)
{
    char dateTime[40] = {0};
    char msgId[16] = {0};
    char frame[360] = {0};
    uint32_t startTick;
    uint32_t lastSampleTick;
    uint32_t timeoutTicks = NASA_LOGIN_ACK_TIMEOUT_SEC * HAL_TICKS_PER_SEC;

    s_loginAcked = 0;
    MakeLoginCode();
    BuildDateTimeAutoFallback(dateTime, sizeof(dateTime));
    (void)snprintf(msgId, sizeof(msgId), "%lu", (unsigned long)s_messageIdNum);
    BuildLoginFrame(frame, sizeof(frame), msgId, dateTime);

    HAL_LOG("[NASA/Login] %s", frame);
    HAL_LOG("[NASA/Login] wait ACK...");
    if (NetworkSendFrame(frame) < 0) return STATE_ERROR_RETRY;
    s_messageIdNum++;

    startTick = GetTickNow();
    lastSampleTick = startTick;
    while (!s_loginAcked) {
        NASA_FeedWatchdog();
        if (Network_RecvPoll() != 0) return STATE_ERROR_RETRY;
        if ((GetTickNow() - startTick) >= timeoutTicks) {
            HAL_LOG("[NASA/Login] ACK timeout");
            return STATE_ERROR_RETRY;
        }
        if ((GetTickNow() - lastSampleTick) >= (uint32_t)HAL_TICKS_PER_SEC) {
            lastSampleTick = GetTickNow();
            OfflineSample();
        }
        HAL_OS_TaskSleep(HAL_TICKS_PER_SEC / 5);
    }

    HAL_LOG("[NASA/Login] ACK ok -> TRACKING");
    s_lastTrackingTick = 0;
    s_trackingImmediateSend = 1;
    s_immediateMsgType = 2;
    s_prevSentHeadingDeg = -1.0;
    s_requestReplayAll = 1;
    return STATE_TRACKING;
}

// Handle tracking and send data
static NasaState_t Handle_StateTracking(void)
{
    HalDateTime_t rtc;
    char dtBuf[40];

    HAL_OS_TaskSleep(TASK_BASE_SLEEP_TICKS);

    if (!CFG_IsDeviceEnabled()) {
        Network_Disconnect();
        return STATE_INIT;
    }

    if (Network_RecvPoll() != 0) {
        s_loginAcked = 0;
        return STATE_ERROR_RETRY;
    }

    /* network available: download AGPS if satellites have not been acquired for a long time, request LBS position when
     * GPS is lost (while asleep GNSS is off, keep the last position) */
    if (!NASA_IsSleeping()) {
        GPS_AgpsPoll();
        GPS_LbsPoll();
    }

    if (s_requestReplayAll) {
        s_requestReplayAll = 0;
        ReplayBurst();
    } else if (Backup_Count() > 0) {
        ReplayBurst();
    }

    HAL_GNSS_GetRtc(&rtc);
    if (rtc.tm_year >= 2020 && rtc.tm_year <= 2100) {
        /* Reset daily counters: DailyRolloverPoll (every state, does not wait for login) */

        /* Reset schedule cmd 32: once every A days (counted from boot), at hour B.
         * Previously A was ignored (reset every day) and after reboot, if still
         * in minute 0 it reset again (lastResetDay went back to -1 after reset). Now
         * it requires uptime >= (A - 1) days + SCHEDULE_RESET_MIN_UPTIME_SEC. */
        if (CFG_Get()->resetEveryDays > 0 &&
            rtc.tm_hour == CFG_Get()->resetAtHour &&
            rtc.tm_min == 0) {
            uint32_t upSec = GetTickNow() / (uint32_t)HAL_TICKS_PER_SEC;
            uint32_t needSec = (uint32_t)(CFG_Get()->resetEveryDays - 1) * 86400u +
                               (uint32_t)SCHEDULE_RESET_MIN_UPTIME_SEC;
            if (upSec >= needSec) {
                NASA_SysReset(RST_CAUSE_SCHEDULE);
            }
        }
    }
    BuildDateTimeAutoFallback(dtBuf, sizeof(dtBuf));
    {
        GpsSnapshot_t gpsTemp = {0};
        GPS_Snapshot(&gpsTemp);
        NASA_ParkUpdate(dtBuf, gpsTemp.lat, gpsTemp.lon, gpsTemp.speedKph);
        NASA_WorkUpdate(dtBuf, gpsTemp.lat, gpsTemp.lon, gpsTemp.speedKph);

        {
            int accOn = IsAccOn();
            int sleeping = NASA_IsSleeping();
            if (s_prevAccOn != accOn) {
                s_prevAccOn = accOn;
                s_trackingImmediateSend = 1;
                s_immediateMsgType = 2;
            }

            {
                int periodSec;
                uint32_t nowTick = GetTickNow();
                uint32_t periodTicks;

                /* Vehicle moved with ACC off: report as frequently as when moving */
                if (!accOn && !s_naActive) periodSec = StoppedPeriodSec();
                else periodSec = GetAdaptivePeriodSec(gpsTemp.speedKph, gpsTemp.headingDeg);

                periodTicks = (uint32_t)periodSec * (uint32_t)HAL_TICKS_PER_SEC;

                /* While asleep: do not send on the period, only send when SleepPoll requests it */
                if (s_trackingImmediateSend || s_lastTrackingTick == 0 ||
                    (!sleeping && (nowTick - s_lastTrackingTick) >= periodTicks)) {
                    uint8_t csq = 0;
                    int msg = s_immediateMsgType;
                    HAL_NET_GetCsq(&csq);
                    s_trackingImmediateSend = 0;
                    s_immediateMsgType = 2;
                    if (SendTrackOrBackup(msg, dtBuf, csq) < 0)
                        return STATE_ERROR_RETRY;
                    s_lastTrackingTick = nowTick;
                    HAL_LOG("[NASA/Tracking] Report sent OK (type=%d, acc=%d, next_in=%ds)", msg, accOn, periodSec);
                }
            }
        }
    }

    return STATE_TRACKING;
}

/** Enable INT1 wake when the sensor is present (at boot or when the sensor recovers) */
static void MotionWakeSetup(void)
{
    if (s_motionWakeOk || !LIS3DSH_IsReady() || LIS3DSH_INT1_PIN < 0) return;
    /* INT1 latched, active low (drv_lis3dsh.c) */
    if (HAL_GPIO_WakeupEnable(LIS3DSH_INT1_PIN, HAL_GPIO_EDGE_FALL, MotionIsr) != 0) {
        HAL_LOG("[LIS3DSH] INT1 wakeup not available on pin %d, polling only", LIS3DSH_INT1_PIN);
    }
    s_motionWakeOk = 1;
}

// Handle initialization
void NASA_Init(void)
{
    s_nasaState = STATE_INIT;
    s_messageIdNum = 1;
    s_loginAcked = 0;

    ParkRules_Init(&s_parkState);
    LxltRules_Init(&s_lxltState);

    DetectResetReason();
    HAL_LOG("[VOLT] boot adc1=%lumV adc2=%lumV (ch%d x%.2f)",
            (unsigned long)HAL_ADC_ReadMv(1), (unsigned long)HAL_ADC_ReadMv(2),
            VOLT_ADC_CHANNEL, (double)VOLT_DIVIDER_RATIO);
    MotionWakeSetup();
    /* External flash init failed at power-on → retry before choosing backup storage */
    if (!EN25_IsReady()) EN25_Init();
    Backup_Init();

    if (CFG_IsDriverLoggedIn()) {
        CFG_SetDriver(CFG_GetDriverName(), CFG_GetDriverLicense(), 0);
        CFG_Save();
    }

    if (HAL_NET_GetImei(s_devImei, sizeof(s_devImei)) != 0)
        strncpy(s_devImei, "UNKNOWN_IMEI", sizeof(s_devImei) - 1);
    if (HAL_NET_GetIccid(s_devIccid, sizeof(s_devIccid)) != 0)
        strncpy(s_devIccid, "UNKNOWN_SIM", sizeof(s_devIccid) - 1);

    HAL_LOG("[NASA] Init IMEI=%s ICCID=%s reset=%s", s_devImei, s_devIccid, s_resetReason);
    s_disconnStartTick = 0;
    NASA_FeedWatchdog();
}
// Refresh watchdog
void NASA_FeedWatchdog(void)
{
    s_lastWatchdogFeedTick = GetTickNow();
}
int NASA_IsStarted(void)
{
    /* NASA_Init feeds the watchdog for the first time at the end of the function */
    return (s_lastWatchdogFeedTick != 0) ? 1 : 0;
}
// Check watchdog
int NASA_IsWatchdogTimeout(void)
{
    uint32_t now = GetTickNow();
    if (s_lastWatchdogFeedTick == 0) return 0;
    if (now >= s_lastWatchdogFeedTick) {
        return ((now - s_lastWatchdogFeedTick) >= (uint32_t)(180 * HAL_TICKS_PER_SEC)) ? 1 : 0;
    }
    return 0;
}

#define NET_DISCONN_RESET_SEC (15 * 60) /* 15 minutes = 900s */
// Check connection timeout
static void CheckNetworkDisconnTimeout(void)
{
    uint32_t now = GetTickNow();
    /* While asleep: disconnect is normal (retries are sparse), do not reset */
    if (!CFG_IsDeviceEnabled() || NASA_IsSleeping()) {
        s_disconnStartTick = 0;
        return;
    }

    if (Network_IsConnected() && s_loginAcked) {
        s_disconnStartTick = 0;
        return;
    }

    if (s_disconnStartTick == 0) {
        s_disconnStartTick = (now != 0) ? now : 1;
        return;
    }

    if (now >= s_disconnStartTick &&
        (now - s_disconnStartTick) >= (uint32_t)(NET_DISCONN_RESET_SEC * HAL_TICKS_PER_SEC)) {
        HAL_LOG("[NASA] Disconnected >15 min (%ds) -> automatic SysReset of the modem...", NET_DISCONN_RESET_SEC);
        NASA_SysReset(RST_CAUSE_NET_DISCONN);
    }
}

void NASA_OnSimChanged(const char *iccid)
{
    if (!iccid || !iccid[0]) return;
    strncpy(s_pendingIccid, iccid, sizeof(s_pendingIccid) - 1);
    s_pendingIccid[sizeof(s_pendingIccid) - 1] = '\0';
    s_simChanged = 1;
}

/** Apply a new ICCID: if it differs from the ICCID in use, log in again */
static void ApplySimChange(void)
{
    if (!s_simChanged) return;
    s_simChanged = 0;
    if (strcmp(s_pendingIccid, s_devIccid) == 0) return;

    HAL_LOG("[NASA] SIM changed %s -> %s, re-login", s_devIccid, s_pendingIccid);
    strncpy(s_devIccid, s_pendingIccid, sizeof(s_devIccid) - 1);
    s_devIccid[sizeof(s_devIccid) - 1] = '\0';
    if (s_nasaState == STATE_TRACKING || s_nasaState == STATE_LOGIN) {
        Network_Disconnect();
        s_loginAcked = 0;
    }
    /* Reconnect immediately, do not wait for the retry loop to finish */
    s_nasaState = STATE_INIT;
}

/** Periodic acceleration log while awake to check LIS3DSH mounting (ACCEL_LOG_SEC) */
static void AccelLogPoll(void)
{
    static uint32_t s_lastTick = 0;
    uint32_t now = GetTickNow();
    int16_t mg[3];

    if (ACCEL_LOG_SEC <= 0 || !LIS3DSH_IsReady() || NASA_IsSleeping()) return;
    if (s_lastTick != 0 && (now - s_lastTick) < SecToTicks(ACCEL_LOG_SEC)) return;
    s_lastTick = NonZeroTick(now);
    if (LIS3DSH_ReadXYZ(mg) == 0) {
        HAL_LOG("[ACCEL] x=%d y=%d z=%d mg", mg[0], mg[1], mg[2]);
    } else {
        HAL_LOG("[ACCEL] read failed");
    }
}

/* ---- LIS3DSH health check (AccelHealthPoll; view with sa,43, disable / enable with na,43,off|on) ---- */
enum {
    ACCEL_FAULT_NONE = 0,
    ACCEL_FAULT_ABSENT,   /* not found / init failed */
    ACCEL_FAULT_I2C,      /* consecutive I2C errors */
    ACCEL_FAULT_ID,       /* consecutive wrong WHO_AM_I */
    ACCEL_FAULT_CONFIG,   /* CTRL_REG4 lost configuration (chip reset itself) */
    ACCEL_FAULT_STUCK,    /* raw X/Y/Z stuck */
    ACCEL_FAULT_GRAVITY,  /* |g| outside the reasonable range for a long time */
    ACCEL_FAULT_VERIFY,   /* just re-inited, wait for ACCEL_VERIFY_OK good checks before using again */
    ACCEL_FAULT_COUNT
};
#define ACCEL_VERIFY_OK 2 /* 2 samples needed to prove the data is not stuck */
static const char *const s_accelFaultName[ACCEL_FAULT_COUNT] = {
    "OK", "khong co cam bien", "loi I2C", "sai WHO_AM_I", "mat cau hinh (reset)",
    "du lieu dung yen", "|g| bat thuong", "dang kiem tra lai"
};
static int      s_accelFault = ACCEL_FAULT_NONE;     /* current state */
static int      s_accelLastFault = ACCEL_FAULT_NONE; /* last error seen (including recovered) */
static int      s_accelFaultCount = 0;               /* fault detections since boot */
static int      s_accelReinitCount = 0;              /* successful re-inits */
static int      s_accelFailCnt = 0;                  /* consecutive I2C / ID errors */
static int      s_accelStuckCnt = 0;
static int      s_accelBadGCnt = 0;
static int      s_accelHaveRaw = 0;
static int16_t  s_accelLastRaw[3];
static int16_t  s_accelLastMg[3];
static int      s_accelLastG = 0;                    /* |g| of the last measurement (mg), 0 = none yet */
static uint32_t s_accelCheckTick = 0;                /* previous check tick, 0 = none yet */
static volatile int s_accelPowerReq = 0;            /* na,43,off|on command: nasa_reporter enables / disables the sensor */
static int      s_accelVerifyCnt = 0;                /* ACCEL_FAULT_VERIFY: consecutive good checks */

/**
 * Sensor usable for shake / tilt wake and turn detection: enabled, initialized,
 * no fault, and re-check passed. On fault only the ACC pin / GPS remain.
 */
static int AccelUsable(void)
{
    return CFG_GetAccelEnabled() && LIS3DSH_IsReady() && s_accelFault == ACCEL_FAULT_NONE;
}

/** While asleep: sensor read failed; after ACCEL_FAIL_MAX consecutive failures drop shake / tilt, wake by ACC only */
static void AccelSleepFail(const char *what)
{
    if (++s_sleepAccelFailCnt < ACCEL_FAIL_MAX) return;
    if (s_accelFault == ACCEL_FAULT_NONE) {
        s_accelFault = ACCEL_FAULT_I2C;
        s_accelLastFault = ACCEL_FAULT_I2C;
        s_accelFaultCount++;
    }
    s_accelFailCnt = 0;
    s_motionArmed = 0;
    s_tiltRefOk = 0;
    HAL_LOG("[SLEEP] accel %s fail %d times -> FAULT #%d, motion / tilt wake off, ACC wake only",
            what, s_sleepAccelFailCnt, s_accelFaultCount);
}

static void AccelHealthReset(void)
{
    s_accelFailCnt = 0;
    s_accelStuckCnt = 0;
    s_accelBadGCnt = 0;
    s_accelHaveRaw = 0;
}

static void AccelSelfTestRun(const char *why)
{
    int16_t d[3] = {0, 0, 0};
    int st = LIS3DSH_SelfTest(d);

    HAL_LOG("[ACCEL/HEALTH] self-test (%s) %s: dX=%d dY=%d dZ=%d mg", why,
            st == 0 ? "PASS" : (st > 0 ? "OUT OF RANGE" : "ERROR"), d[0], d[1], d[2]);
}

static void AccelFault(int fault)
{
    s_accelFault = fault;
    s_accelLastFault = fault;
    s_accelFaultCount++;
    HAL_LOG("[ACCEL/HEALTH] FAULT #%d: %s -> re-init", s_accelFaultCount, s_accelFaultName[fault]);
}

/** Re-init LIS3DSH; @return 0 on success */
static int AccelReinit(void)
{
    AccelHealthReset();
    if (LIS3DSH_Init() != 0) {
        s_accelFault = ACCEL_FAULT_ABSENT;
        HAL_LOG("[ACCEL/HEALTH] re-init failed, retry in %ds", ACCEL_REINIT_SEC);
        return -1;
    }
    s_accelReinitCount++;
    /* Chip answering I2C does not prove the data is correct (stuck / wrong |g| can still init):
     * do not use it until the periodic check confirms it again */
    s_accelFault = (ACCEL_HEALTH_SEC > 0) ? ACCEL_FAULT_VERIFY : ACCEL_FAULT_NONE;
    s_accelVerifyCnt = 0;
    s_turnLevel = 0;
    s_turnPending = 0;
    HAL_LOG("[ACCEL/HEALTH] re-init OK (#%d)%s", s_accelReinitCount,
            (s_accelFault == ACCEL_FAULT_VERIFY) ? ", verify before use" : "");
    AccelSelfTestRun("re-init");
    MotionWakeSetup(); /* sensor was absent at boot and is only detected now */
    return 0;
}

/**
 * Runs every nasa_reporter loop while awake (not while sensitivity is being tested because
 * SM1 is loaded). Every ACCEL_HEALTH_SEC: read WHO_AM_I, CTRL_REG4, one XYZ sample.
 *  - I2C error / wrong ID ACCEL_FAIL_MAX times in a row, or configuration lost -> re-init;
 *  - raw X/Y/Z identical ACCEL_STUCK_MAX times (a real sensor always has a few LSB of noise),
 *    or |g| outside [ACCEL_G_MIN_MG, ACCEL_G_MAX_MG] ACCEL_BAD_G_MAX times -> re-init;
 *  - no sensor: retry init every ACCEL_REINIT_SEC.
 */
static void AccelHealthPoll(void)
{
    uint32_t now = GetTickNow();
    Lis3dshCheck_t c;
    int rc, k, fault = ACCEL_FAULT_NONE;
    int moved = 0; /* previous sample exists and this sample differs: data is not stuck */
    double g2;

    if (s_accelPowerReq) {
        s_accelPowerReq = 0;
        if (!CFG_GetAccelEnabled()) {
            s_turnLevel = 0;
            s_turnPending = 0;
            AccelHealthReset();
            s_accelFault = ACCEL_FAULT_NONE;
            HAL_LOG("[ACCEL] disabled by cmd 43 off -> power down %s", LIS3DSH_PowerDown() == 0 ? "OK" : "fail");
            return;
        }
        if (!LIS3DSH_IsReady()) {
            HAL_LOG("[ACCEL] enabled by cmd 43 on -> init");
            s_accelCheckTick = NonZeroTick(now);
            (void)AccelReinit();
            return;
        }
    }
    if (!CFG_GetAccelEnabled()) return; /* disabled with na,43,off: no checks, no re-init attempts */
    if (ACCEL_HEALTH_SEC <= 0 || NASA_IsSleeping()) return;
    if (!LIS3DSH_IsReady()) {
        s_accelFault = ACCEL_FAULT_ABSENT;
        if (s_accelCheckTick != 0 && (now - s_accelCheckTick) < SecToTicks(ACCEL_REINIT_SEC)) return;
        s_accelCheckTick = NonZeroTick(now);
        HAL_LOG("[ACCEL/HEALTH] sensor not ready, try init");
        (void)AccelReinit();
        return;
    }
    if (s_accelCheckTick != 0 && (now - s_accelCheckTick) < SecToTicks(ACCEL_HEALTH_SEC)) return;
    s_accelCheckTick = NonZeroTick(now);

    rc = LIS3DSH_Check(&c);
    if (rc == LIS3DSH_CHECK_I2C || rc == LIS3DSH_CHECK_ID) {
        s_accelFailCnt++;
        HAL_LOG("[ACCEL/HEALTH] %s (WHO_AM_I=%d) %d/%d", (rc == LIS3DSH_CHECK_I2C) ? "I2C error" : "bad ID",
                c.whoAmI, s_accelFailCnt, ACCEL_FAIL_MAX);
        if (s_accelFailCnt >= ACCEL_FAIL_MAX) fault = (rc == LIS3DSH_CHECK_I2C) ? ACCEL_FAULT_I2C : ACCEL_FAULT_ID;
    } else if (rc == LIS3DSH_CHECK_CONFIG) {
        HAL_LOG("[ACCEL/HEALTH] CTRL_REG4=0x%02X lost config", c.ctrl4 & 0xFF);
        fault = ACCEL_FAULT_CONFIG;
    } else {
        s_accelFailCnt = 0;
        memcpy(s_accelLastMg, c.mg, sizeof(c.mg));
        g2 = 0.0;
        for (k = 0; k < 3; k++) g2 += (double)c.mg[k] * c.mg[k];
        s_accelLastG = (int)(sqrt(g2) + 0.5);

        if (s_accelHaveRaw && memcmp(s_accelLastRaw, c.raw, sizeof(c.raw)) == 0) {
            s_accelStuckCnt++;
        } else {
            moved = s_accelHaveRaw;
            s_accelStuckCnt = 0;
        }
        memcpy(s_accelLastRaw, c.raw, sizeof(c.raw));
        s_accelHaveRaw = 1;

        if (s_accelLastG < ACCEL_G_MIN_MG || s_accelLastG > ACCEL_G_MAX_MG) {
            s_accelBadGCnt++;
            HAL_LOG("[ACCEL/HEALTH] |g|=%dmg out of %d..%d (%d/%d)", s_accelLastG,
                    ACCEL_G_MIN_MG, ACCEL_G_MAX_MG, s_accelBadGCnt, ACCEL_BAD_G_MAX);
        } else {
            s_accelBadGCnt = 0;
        }
        if (s_accelStuckCnt >= ACCEL_STUCK_MAX) fault = ACCEL_FAULT_STUCK;
        else if (s_accelBadGCnt >= ACCEL_BAD_G_MAX) fault = ACCEL_FAULT_GRAVITY;

        /* Faulted / waiting for re-check: after ACCEL_VERIFY_OK consecutive good checks, use again */
        if (s_accelFault != ACCEL_FAULT_NONE && fault == ACCEL_FAULT_NONE) {
            if (moved && s_accelBadGCnt == 0) {
                if (++s_accelVerifyCnt >= ACCEL_VERIFY_OK) {
                    s_accelFault = ACCEL_FAULT_NONE;
                    s_accelVerifyCnt = 0;
                    HAL_LOG("[ACCEL/HEALTH] verified OK (|g|=%dmg) -> motion / tilt / turn back on", s_accelLastG);
                }
            } else {
                s_accelVerifyCnt = 0;
            }
        }
    }
    if (rc != LIS3DSH_CHECK_OK) s_accelVerifyCnt = 0;
    if (fault != ACCEL_FAULT_NONE) {
        AccelFault(fault);
        if (AccelReinit() == 0) s_accelCheckTick = NonZeroTick(GetTickNow());
    }
}

void NASA_AccelPowerRequest(void)
{
    s_accelPowerReq = 1;
}

const char *NASA_AccelStateName(void)
{
    if (!CFG_GetAccelEnabled()) return "TAT";
    return s_accelFaultName[LIS3DSH_IsReady() ? s_accelFault : ACCEL_FAULT_ABSENT];
}

int NASA_AccelStatus(char *buf, int len)
{
    int16_t d[3] = {0, 0, 0};
    int st = LIS3DSH_GetLastSelfTest(d);
    const char *stName = (st == 0) ? "PASS" : (st == 1) ? "LECH" : (st == -1) ? "LOI" : "chua chay";
    int n;

    if (!buf || len <= 0) return 0;
    n = snprintf(buf, (size_t)len,
                 "%s, addr 0x%02X, x=%d y=%d z=%d |g|=%dmg, self-test %s (%d,%d,%d), loi %d lan (cuoi: %s), khoi tao lai %d",
                 NASA_AccelStateName(),
                 LIS3DSH_GetAddr(), s_accelLastMg[0], s_accelLastMg[1], s_accelLastMg[2], s_accelLastG,
                 stName, d[0], d[1], d[2], s_accelFaultCount, s_accelFaultName[s_accelLastFault],
                 s_accelReinitCount);
    return (n < 0) ? 0 : n;
}

int NASA_MotionInfo(int *thrMg)
{
    if (thrMg) *thrMg = s_motionThrMg;
    return s_motionWakeOk;
}

static void TurnSetLevel(int level, double speedKph)
{
    static const char *const names[] = {"end", "turn", "sharp"};
    double v = speedKph / 3.6;
    /* Estimated yaw rate: a_lateral / v (rad/s -> deg/s) */
    double yawDps = (v > 0.5) ? ((double)s_turnLatMg * 9.80665 / 1000.0) / v * 57.2958 : 0.0;

    s_turnLevel = level;
    HAL_LOG("[TURN] %s: lat=%dmg long=%dmg v=%.0fkm/h yaw~%.0fdeg/s -> period %ds",
            names[level], s_turnLatMg, s_turnLongMg, speedKph, yawDps,
            TurnPeriodSec(level));
}

/**
 * Confirm a turn from lateral acceleration, runs every nasa_reporter loop (~1 s) while awake.
 *
 * Sensor mounting orientation is unknown, so:
 *  - gravity is estimated with a low-pass filter of the acceleration vector (fast when stopped,
 *    very slow when moving, frozen while turning);
 *  - lateral acceleration = the component perpendicular to gravity (vertical bumps removed), minus the longitudinal
 *    part computed from GPS speed change (accel / brake);
 *  - each measurement is a FIFO average over ~1 s, so road vibration is already filtered.
 * The new level must hold for ACCEL_TURN_CONFIRM_SEC (enter) / ACCEL_TURN_RELEASE_SEC (exit)
 * consecutive seconds; the exit threshold is lower than the enter threshold (30% hysteresis).
 */
static void TurnPoll(void)
{
    GpsSnapshot_t gps = {0};
    int32_t a[3];
    int n = 0, k, level, thrTurn, thrSharp;
    double speed, gn, dot, h2, lat2;
    float alpha;

    if (!ACCEL_TURN_ENABLE || !AccelUsable() || NASA_IsSleeping()) {
        s_turnLevel = 0;
        s_turnPending = 0;
        return;
    }
    if (LIS3DSH_ReadAvgXYZ(a, &n) != 0 || n < 5) return; /* first call only enables the FIFO */

    GPS_Snapshot(&gps);
    speed = gps.valid ? gps.speedKph : 0.0;
    if (gps.valid && gps.fixTick != s_turnPrevFixTick) {
        uint32_t dtTicks = gps.fixTick - s_turnPrevFixTick;
        if (s_turnPrevSpeed >= 0.0 && dtTicks >= HAL_TICKS_PER_SEC / 2 && dtTicks <= 5 * HAL_TICKS_PER_SEC) {
            double dv = (speed - s_turnPrevSpeed) / 3.6;                     /* m/s */
            double acc = dv / ((double)dtTicks / HAL_TICKS_PER_SEC);         /* m/s^2 */
            s_turnLongMg = (int)(fabs(acc) / 9.80665 * 1000.0);
        }
        s_turnPrevSpeed = speed;
        s_turnPrevFixTick = gps.fixTick;
    } else if (!gps.valid) {
        s_turnPrevSpeed = -1.0;
        s_turnLongMg = 0;
    }

    if (!s_gravOk) {
        for (k = 0; k < 3; k++) s_gravEst[k] = (float)a[k];
        s_gravOk = 1;
        return;
    }
    alpha = (speed < 3.0) ? 0.3f : (s_turnLevel ? 0.0f : (1.0f / ACCEL_TURN_GRAVITY_TAU_SEC));
    for (k = 0; k < 3; k++) s_gravEst[k] += alpha * ((float)a[k] - s_gravEst[k]);

    gn = sqrt((double)s_gravEst[0] * s_gravEst[0] + (double)s_gravEst[1] * s_gravEst[1] +
              (double)s_gravEst[2] * s_gravEst[2]);
    if (gn < 500.0) return; /* gravity not estimated yet */
    dot = ((double)a[0] * s_gravEst[0] + (double)a[1] * s_gravEst[1] + (double)a[2] * s_gravEst[2]) / gn;
    h2 = (double)a[0] * a[0] + (double)a[1] * a[1] + (double)a[2] * a[2] - dot * dot; /* |horizontal component|^2 */
    lat2 = h2 - (double)s_turnLongMg * s_turnLongMg;
    s_turnLatMg = (lat2 > 0.0) ? (int)sqrt(lat2) : 0;

    thrTurn = (s_turnLevel >= 1) ? ACCEL_TURN_MG * 7 / 10 : ACCEL_TURN_MG;
    thrSharp = (s_turnLevel >= 2) ? ACCEL_TURN_SHARP_MG * 7 / 10 : ACCEL_TURN_SHARP_MG;
    level = 0;
    /* Longitudinal acceleration greater than lateral = braking / accelerating, not a turn */
    if (speed >= HEADING_MIN_SPEED_KPH && s_turnLatMg > s_turnLongMg) {
        if (s_turnLatMg >= thrSharp) level = 2;
        else if (s_turnLatMg >= thrTurn) level = 1;
    }
    if (level == s_turnLevel) {
        s_turnPending = 0;
        return;
    }
    if (++s_turnPending >= ((level > s_turnLevel) ? ACCEL_TURN_CONFIRM_SEC : ACCEL_TURN_RELEASE_SEC)) {
        s_turnPending = 0;
        TurnSetLevel(level, speed);
    }
}

/** ACC wire reports off and is trusted (accMode 1, or 2 and the wire has been seen on) */
static int WireAccOffTrusted(void)
{
    int mode = CFG_GetAccMode();

    if (s_accRaw != 0) return 0; /* on, or pin not read yet */
    return (mode == 1 || (mode == 2 && s_accWireSeenOn)) ? 1 : 0;
}

static double DistanceM(double lat1, double lon1, double lat2, double lon2)
{
    const double rad = 3.14159265358979 / 180.0;
    double dLat = (lat2 - lat1) * rad;
    double dLon = (lon2 - lon1) * rad;
    double a = sin(dLat / 2) * sin(dLat / 2) +
               cos(lat1 * rad) * cos(lat2 * rad) * sin(dLon / 2) * sin(dLon / 2);
    if (a > 1.0) a = 1.0;
    return 6371000.0 * 2.0 * asin(sqrt(a));
}

/** Warning SMS that the vehicle moved with ACC off, to owner numbers 1 and 2 (commands 17, 18) */
static void NoAccMoveSms(const GpsSnapshot_t *gps, int distM)
{
    char msg[160];
    int i, sent = 0;
    uint32_t now = GetTickNow();

    if (!NOACC_MOVE_SMS_ENABLE) return;
    if (s_naSmsTick != 0 && (now - s_naSmsTick) < SecToTicks(NOACC_MOVE_SMS_MIN_SEC)) {
        HAL_LOG("[NOACC] SMS skipped (last %lus ago)",
                (unsigned long)((now - s_naSmsTick) / HAL_TICKS_PER_SEC));
        return;
    }
    snprintf(msg, sizeof(msg), "CANH BAO %s: xe di chuyen khi tat may, %.0fkm/h, cach cho do %dm "
             "https://maps.google.com/maps?q=%.6f,%.6f",
             CFG_GetPlate(), gps->speedKph, distM, gps->lat, gps->lon);
    for (i = 1; i <= 2; i++) {
        const char *ph = CFG_GetPhone(i);
        if (!ph || !ph[0]) continue;
        NASA_FeedWatchdog();
        HAL_LOG("[NOACC] SMS to %s %s", ph, (HAL_SMS_Send(ph, msg) == 0) ? "OK" : "fail");
        sent = 1;
    }
    if (sent) s_naSmsTick = NonZeroTick(now);
    else HAL_LOG("[NOACC] no owner phone (cmd 17/18) -> no SMS");
}

static void NoAccMoveReset(void)
{
    s_naActive = 0;
    s_naRefOk = 0;
    s_naRefFresh = 0;
    s_naSpeedTick = 0;
    s_naStopTick = 0;
}

/**
 * Vehicle moving with ACC off (pushed / towed / carried), called every awake loop. When the ACC
 * wire is off, FilterMovingStatus treats the vehicle as stationary regardless of speed, so this
 * checks GPS speed (real fix) and displacement from the park location directly.
 */
static void NoAccMovePoll(void)
{
    GpsSnapshot_t gps = {0};
    uint32_t now = GetTickNow();
    double thresh = (double)CFG_GetSpeedThresh();
    int fresh, fast, distM = -1;

    if (!NOACC_MOVE_ENABLE || !WireAccOffTrusted()) {
        if (s_naActive) HAL_LOG("[NOACC] end: ACC on");
        NoAccMoveReset();
        return;
    }
    if (thresh <= 0.0) thresh = 3.0;
    GPS_Snapshot(&gps);
    fresh = (gps.valid && gps.source == GPS_SRC_GNSS && (gps.lat != 0.0 || gps.lon != 0.0));
    fast = (fresh && gps.speedKph > thresh) ? 1 : 0;

    /* Park location: real fix while stationary; if none yet, temporarily use the last saved GNSS position */
    if (!s_naActive && !s_naRefFresh && fresh && !fast) {
        s_naRefLat = gps.lat;
        s_naRefLon = gps.lon;
        s_naRefOk = 1;
        s_naRefFresh = 1;
    } else if (!s_naRefOk && gps.source == GPS_SRC_HOLD && (gps.lat != 0.0 || gps.lon != 0.0)) {
        s_naRefLat = gps.lat;
        s_naRefLon = gps.lon;
        s_naRefOk = 1;
    }

    if (!s_naActive) {
        uint32_t confirm = SecToTicks(NOACC_MOVE_CONFIRM_SEC);

        if (!fast) {
            s_naSpeedTick = 0;
            return;
        }
        if (s_naSpeedTick == 0) {
            s_naSpeedTick = NonZeroTick(now);
            return;
        }
        if (s_naRefOk) {
            distM = (int)DistanceM(s_naRefLat, s_naRefLon, gps.lat, gps.lon);
            if ((now - s_naSpeedTick) < confirm || distM < NOACC_MOVE_MIN_DIST_M) return;
        } else if ((now - s_naSpeedTick) < 3u * confirm) {
            return; /* park location unknown: trust speed only, wait longer */
        }
        s_naActive = 1;
        s_naStopTick = 0;
        HAL_LOG("[NOACC] start: ACC off but %.1fkm/h for %lus, %dm from park (%s) -> report now, no sleep",
                gps.speedKph, (unsigned long)((now - s_naSpeedTick) / HAL_TICKS_PER_SEC), distM,
                s_naRefOk ? (s_naRefFresh ? "fix" : "last pos") : "unknown");
        s_trackingImmediateSend = 1;
        s_immediateMsgType = 2;
        NoAccMoveSms(&gps, distM);
        return;
    }

    /* Warning active: stationary (or fix lost) long enough ends it; the new park location is taken from scratch */
    if (fast) {
        s_naStopTick = 0;
        return;
    }
    if (s_naStopTick == 0) {
        s_naStopTick = NonZeroTick(now);
        return;
    }
    if ((now - s_naStopTick) < SecToTicks(NOACC_MOVE_END_SEC)) return;
    HAL_LOG("[NOACC] end: still %ds", NOACC_MOVE_END_SEC);
    NoAccMoveReset();
    s_trackingImmediateSend = 1;
    s_immediateMsgType = 2;
}

int NASA_IsMovingNoAcc(void)
{
    return s_naActive;
}

int NASA_IsPeriodicWake(void)
{
    return (s_pwrState == PWR_AWAKE && s_periodicWake) ? 1 : 0;
}

// Main NASA logic
void NASA_RunStep(void)
{
    static uint32_t s_lastCfgFlushTick = 0;
    uint32_t nowFlush = GetTickNow();

    /* Deep sleep: only read ACC / accelerometer, do nothing else */
    if (s_pwrState == PWR_SLEEP) {
        SleepDeepStep();
        return;
    }

    NASA_FeedWatchdog();
    DailyRolloverPoll();
    SleepPoll();
    if (NASA_IsSleeping()) return; /* just entered sleep: next loop runs SleepDeepStep */
    NoAccMovePoll();
    AccelHealthPoll();
    AccelLogPoll();
    TurnPoll();
    ApplySimChange();
    CheckNetworkDisconnTimeout();
    if (s_lastCfgFlushTick == 0 ||
        (nowFlush - s_lastCfgFlushTick) >= (uint32_t)(10 * HAL_TICKS_PER_SEC)) {
        s_lastCfgFlushTick = nowFlush;
        CFG_FlushDirty();
    }
    switch (s_nasaState) {
    case STATE_INIT:
        s_nasaState = Handle_StateInit(NASA_PDP_ID);
        break;
    case STATE_CONNECT:
        s_nasaState = Handle_StateConnect();
        break;
    case STATE_LOGIN:
        s_nasaState = Handle_StateLogin();
        break;
    case STATE_TRACKING:
        s_nasaState = Handle_StateTracking();
        break;
    case STATE_ERROR_RETRY:
    default:
        Network_Disconnect();
        s_loginAcked = 0;
        {
            int sec;
            HAL_LOG("[NASA/Retry] wait %ds", ERROR_RETRY_DELAY_SEC);
            for (sec = 0; sec < ERROR_RETRY_DELAY_SEC; sec++) {
                NASA_FeedWatchdog();
                CheckNetworkDisconnTimeout();
                HAL_OS_TaskSleep(HAL_TICKS_PER_SEC);
                SleepPoll();
                if (NASA_IsSleeping()) break; /* entered deep sleep: stop trying to connect */
                NoAccMovePoll();
                OfflineSample();
            }
        }
        s_nasaState = STATE_INIT;
        break;
    }
}
// Set ACC
void NASA_SetAcc(int accVal)
{
    s_accRaw = accVal ? 1 : 0;
    if (accVal) s_accWireSeenOn = 1;
}
// Check session
int NASA_IsSessionActive(void)
{
    return (s_loginAcked && (s_nasaState == STATE_LOGIN || s_nasaState == STATE_TRACKING)) ? 1 : 0;
}

// Request immediate message send
void NASA_RequestImmediate(int msgType)
{
    s_immediateMsgType = (msgType == 7) ? 7 : 2;
    s_trackingImmediateSend = 1;
}

// Request replay
void NASA_RequestReplay(const char *fromDt, const char *toDt)
{
    (void)fromDt;
    (void)toDt;
    s_requestReplayAll = 1;
}
// Clear backup data
void NASA_ClearBackup(void)
{
    Backup_Clear();
}

// Clear all data
void NASA_ClearAllData(void)
{
    Backup_Clear();
    GPS_ResetOdometer();
}
// Handle login
void NASA_DriverLogin(void)
{
    char dt[40] = {0};
    GpsSnapshot_t gps = {0};
    LxltEvent_t evt = {0};

    BuildDateTimeAutoFallback(dt, sizeof(dt));
    GPS_Snapshot(&gps);
    if (s_lxltState.workActive) return;

    CFG_SetDriver(CFG_GetDriverName(), CFG_GetDriverLicense(), 1);
    LxltRules_StartSession(&s_lxltState, dt, gps.lat, gps.lon, gps.totalKm, GetTickNow(), 0, &evt);
    NASA_WorkSendEvent(&evt);
}

// Handle logout
void NASA_DriverLogout(void)
{
    char dt[40] = {0};
    GpsSnapshot_t gps = {0};
    LxltEvent_t evt = {0};

    if (!s_lxltState.workActive && !CFG_IsDriverLoggedIn()) return;
    BuildDateTimeAutoFallback(dt, sizeof(dt));
    GPS_Snapshot(&gps);
    if (s_lxltState.workActive) {
        LxltRules_EndSession(&s_lxltState, dt, gps.lat, gps.lon, GetTickNow(), (uint32_t)HAL_TICKS_PER_SEC, &evt);
        CFG_SetDriver(CFG_GetDriverName(), CFG_GetDriverLicense(), 0);
        NASA_WorkSendEvent(&evt);
    } else {
        CFG_SetDriver(CFG_GetDriverName(), CFG_GetDriverLicense(), 0);
    }
}

uint32_t NASA_GetNextMessageId(void)
{
    return s_messageIdNum++;
}
