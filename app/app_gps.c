/**
 * @file app_gps.c
 * @brief GPS / GNSS processing -- NASA Tracking
 *
 * GPS_Init() registers GPS_OnUrcString() as the HAL callback (HAL_GNSS_SetLineCallback);
 * the port gnss_task delivers each GNSS URC line there.
 * The line is parsed into a sample (GnssSample_t), then ApplySample() updates in
 * order: moving / stopped / parked filter -> latest data -> odometer -> stationary
 * anchor -> debug log. Other tasks read via GPS_Snapshot().
 *
 * This file does not include the SDK: time / RTC via HAL_GNSS_*, mutex via HAL_OS_*.
 */
#include "hal/hal_log.h"
#include "hal/hal_os.h"
#include "hal/hal_gnss.h"
#include "hal/hal_fs.h"
#include "app_config.h"
#include "app_cfg.h"
#include "app_utils.h"
#include "app_gps.h"
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NASA_PI 3.14159265358979323846
#define RAD_PER_DEG (NASA_PI / 180.0)
#define EARTH_RADIUS_KM 6371.0
#define GPS_MIN_SATS_FOR_FIX 5

/* ============================== State ===================================== */

/* Latest GPS data -- protected by s_gpsDataMutex */
static HalMutexRef_t s_gpsDataMutex = NULL;
static double   s_lastLat        = 0.0;  /* 0,0 = no fix yet; while stationary this is the anchor */
static double   s_lastLon        = 0.0;
static double   s_lastSpeedKph   = 0.0;  /* 0 when not moving */
static double   s_lastHeadingDeg = 0.0;  /* updated only while moving */
static int      s_lastSatellites = 0;    /* sum of all constellations */
static double   s_lastHdop       = 0.0;  /* 0 = URC did not report HDOP */
static int      s_satSys[4]      = {0};  /* satellite count by constellation GPS / GLONASS / GALILEO / BEIDOU */
static uint32_t s_lastFixTick    = 0;    /* last GNSS sample with a position (including < 5 satellites) */
static double   s_holdLat        = 0.0;  /* last valid position, used when GPS is lost */
static double   s_holdLon        = 0.0;
static uint32_t s_validFixTick   = 0;    /* tick of the last valid fix, 0 = none since boot */

/* LBS position when GPS is lost (GPS_LbsPoll). Used only when newer than the last valid fix */
static double   s_lbsLat         = 0.0;
static double   s_lbsLon         = 0.0;
static int      s_lbsAccM        = 0;
static uint32_t s_lbsTick        = 0;    /* 0 = no LBS position */

/* Last valid position saved to NASA_POS_FILE (PosPersistPoll) */
#define POS_FILE_MAGIC_V1 0x504F5331u      /* "POS1": old format, no save time */
#define POS_FILE_MAGIC    0x504F5332u      /* "POS2" */
typedef struct {
    uint32_t magic;
    double   lat;
    double   lon;
    uint32_t checksum;   /* Buffer_GetChecksum of the fields above */
} PosFileV1_t;
typedef struct {
    uint32_t magic;
    uint32_t savedSec;   /* RTC time at save (seconds since 2000), 0 = no time yet */
    double   lat;
    double   lon;
    uint32_t checksum;   /* Buffer_GetChecksum of the fields above */
} PosFile_t;
static double   s_posSavedLat      = 0.0;
static double   s_posSavedLon      = 0.0;
static uint32_t s_posSaveTick      = 0;
static uint32_t s_posLoadedSec     = 0;    /* save time of the record read at boot */

/* UTC time from GNSS */
static HalDateTime_t s_lastGnssTime     = {0};
static uint32_t      s_lastGnssTimeTick = 0;
static int           s_hasGnssTime      = 0;

/* Moving / stopped / parked state (FilterMovingStatus) */
static int          s_isMovingNow      = 0;
static int          s_isParkedNow      = 0;
static int          s_isCoastingToPark = 0;  /* ACC is off but the vehicle is still coasting */
/* ACC wire, from the gpio_status task. -1 = pin never read: if unknown, do not treat as ACC OFF */
static volatile int s_accWireOn        = -1;
/* ACC wire has reported ON since boot = vehicle is wired (used for accMode 2) */
static volatile int s_accWireSeenOn    = 0;

/* Stationary anchor (ApplyStationaryAnchor) */
static double s_anchorLat        = 0.0;  /* 0,0 = not anchored yet */
static double s_anchorLon        = 0.0;
static double s_anchorSumLat     = 0.0;  /* sum of samples merged into the anchor */
static double s_anchorSumLon     = 0.0;
static int    s_anchorN          = 0;    /* sample count in the anchor */
static int    s_anchorGood       = 0;    /* 1 = anchor is based on good-HDOP samples */
static int    s_anchorRejectRun  = 0;    /* consecutive good samples rejected for being far from the average */
/* The sample just applied has speed > threshold (FilterMovingStatus). This sample is not merged into
 * the anchor: the vehicle is rolling (moving not yet confirmed) or it is noise, so the anchor is not
 * dragged with the vehicle and delay displacement-based moving confirmation */
static int    s_sampleAboveThresh = 0;

/* Odometer (UpdateOdometer) */
static double   s_totalKm          = 0.0;
static double   s_prevLat          = 0.0;  /* reference point, 0,0 = none yet */
static double   s_prevLon          = 0.0;
static uint32_t s_prevOdomTick     = 0;
static uint32_t s_gpsLossStartTick = 0;    /* 0 = GPS currently available */
static int      s_odomRefDropped   = 0;    /* reference point already dropped during this GPS loss */

/* Save daily km to NASA_ODOM_FILE so a reboot (power loss, scheduled reset
 * cmd 32) does not zero daily km. Read / write while holding s_gpsDataMutex. */
#define ODOM_FILE_MAGIC_V1 0x4F444F31u     /* "ODO1": old format, km only */
#define ODOM_FILE_MAGIC    0x4F444F32u     /* "ODO2": km + position + save time */
typedef struct {
    uint32_t magic;
    int32_t  mday;       /* date (RTC) at save, 0 = no time yet */
    double   totalKm;
    uint32_t checksum;   /* Buffer_GetChecksum of the fields above */
} OdomFileV1_t;
/* Also save the position matching this km and the save time: a reboot mid-route then bridges
 * the stretch from the saved position to the first fix (BootBridgeOdometer), so the unsaved
 * driving stretch and the stretch during reboot are not lost. */
typedef struct {
    uint32_t magic;
    int32_t  mday;       /* date (RTC) at save as YYYYMMDD (first trial: day-of-month 1..31 only), 0 = no time yet */
    double   totalKm;
    double   lat;       /* valid position at save, 0,0 = none yet */
    double   lon;
    uint32_t savedSec;   /* RTC time at save (seconds since 2000), 0 = no time yet */
    uint32_t checksum;   /* Buffer_GetChecksum of the fields above */
} OdomFile_t;
static double   s_odomSavedKm      = 0.0;
static uint32_t s_odomSaveTick     = 0;    /* 0 = never saved since boot */
static int      s_odomSaveWasMoving = 0;
/* Km bridge point after reboot (read from NASA_ODOM_FILE), handled at the first fix */
static int      s_bootBridgePending = 0;
static double   s_bootBridgeLat     = 0.0;
static double   s_bootBridgeLon     = 0.0;
static uint32_t s_bootBridgeSec     = 0;

/* Debug: tick when AGPS was requested, to measure time-to-fix after AGPS; 0 = not measuring */
static uint32_t s_agpsReqTick = 0;

/** One GNSS sample parsed from a URC, not yet applied to state */
typedef struct {
    double lat;          /* decimal degrees, + = North */
    double lon;          /* decimal degrees, + = East */
    double speedKph;
    double headingDeg;
    double hdop;         /* 0 = none */
    int    satellites;   /* sum of all constellations */
    int    satSys[4];    /* by constellation, 0 if the URC does not split them */
} GnssSample_t;

/* ============================== GNSS time ================================= */

/**
 * Set the RTC from GNSS time (Vietnam time): if the RTC has no time, set it immediately; if the RTC
 * already has time, correct it only while there is a fix (satellite time is trusted) and drift > RTC_MAX_DRIFT_SEC.
 */
static void MaybeSyncRtcFromGnss(const HalDateTime_t *utc)
{
    HalDateTime_t rtc;
    HalDateTime_t local;

    if (utc == NULL || utc->tm_year < 2020 || utc->tm_year > 2100) return;

    memset(&rtc, 0, sizeof(rtc));
    HAL_GNSS_GetRtc(&rtc);
    if (UTIL_DateTimeToSec(&rtc) != 0 && s_lastSatellites < GPS_MIN_SATS_FOR_FIX) return;

    local = *utc;
    UTIL_AddSecondsToDateTime(&local, (int32_t)NASA_GNSS_UTC_OFFSET_HOURS * 3600);
    (void)UTIL_CorrectRtc(&local, "GNSS");
}

/** Store UTC time from the URC and sync the RTC if needed */
static void StoreGnssUtcTime(const HalDateTime_t *utc)
{
    if (utc == NULL || utc->tm_year < 2020 || utc->tm_year > 2100) return;
    HAL_OS_MutexLock(s_gpsDataMutex);
    s_lastGnssTime     = *utc;
    s_hasGnssTime      = 1;
    s_lastGnssTimeTick = GetTickNow();
    HAL_OS_MutexUnlock(s_gpsDataMutex);
    MaybeSyncRtcFromGnss(utc);
}

/**
 * @brief Local datetime (UTC+7) from the latest GNSS time, plus elapsed time.
 * @return 1 on success, 0 if there is no valid GNSS time yet.
 */
int GPS_FormatLocalDateTime(char *dateTime, uint32_t dateTimeSize)
{
    HalDateTime_t local;
    uint32_t ageSec;
    uint32_t now;

    if ((dateTime == NULL) || (dateTimeSize == 0)) return 0;
    if (!s_hasGnssTime) return 0;

    HAL_OS_MutexLock(s_gpsDataMutex);
    local  = s_lastGnssTime;
    now    = GetTickNow();
    ageSec = (now >= s_lastGnssTimeTick)
                 ? ((now - s_lastGnssTimeTick) / (uint32_t)HAL_TICKS_PER_SEC)
                 : 0;
    HAL_OS_MutexUnlock(s_gpsDataMutex);

    UTIL_AddSecondsToDateTime(&local, (int32_t)NASA_GNSS_UTC_OFFSET_HOURS * 3600 + (int32_t)ageSec);
    if (local.tm_year < 2020 || local.tm_year > 2100) return 0;

    (void)snprintf(dateTime, dateTimeSize, "%04d-%02d-%02d %02d:%02d:%02d",
                   local.tm_year, local.tm_mon, local.tm_mday,
                   local.tm_hour, local.tm_min, local.tm_sec);
    return 1;
}

/* ============================== Public API ================================ */

/** Date from the RTC as YYYYMMDD (same as ResetDailyCountersIfNeeded), 0 if the RTC has no time yet */
static int OdomRtcMday(void)
{
    HalDateTime_t rtc;

    memset(&rtc, 0, sizeof(rtc));
    if (HAL_GNSS_GetRtc(&rtc) != 0) return 0;
    if (rtc.tm_year < 2020 || rtc.tm_year > 2100) return 0;
    if (rtc.tm_mon < 1 || rtc.tm_mon > 12) return 0;
    if (rtc.tm_mday < 1 || rtc.tm_mday > 31) return 0;
    return (int)rtc.tm_year * 10000 + (int)rtc.tm_mon * 100 + (int)rtc.tm_mday;
}

/** Saved date differs from today; old save-date format (day-of-month 1..31 only) is compared by day */
static int OdomDayDiffers(int saved, int today)
{
    if (saved <= 31) return saved != (today % 100);
    return saved != today;
}

/** RTC time in seconds since 2000-01-01, 0 if the RTC has no time yet */
static uint32_t RtcSeconds(void)
{
    HalDateTime_t rtc;

    memset(&rtc, 0, sizeof(rtc));
    if (HAL_GNSS_GetRtc(&rtc) != 0) return 0;
    return UTIL_DateTimeToSec(&rtc);
}

/** Write daily km (with last valid position and time) to file. The record is fixed-size so
 *  overwrite it; do not delete the file first (power loss between delete and write would lose km).
 *  Call while holding s_gpsDataMutex. */
static void OdomFileWrite(double km)
{
    OdomFile_t rec;
    HalFile_t fp;

    memset(&rec, 0, sizeof(rec));
    rec.magic = ODOM_FILE_MAGIC;
    rec.mday = OdomRtcMday();
    rec.totalKm = km;
    rec.lat = s_holdLat;
    rec.lon = s_holdLon;
    rec.savedSec = RtcSeconds();
    rec.checksum = Buffer_GetChecksum((const uint8_t *)&rec, (uint32_t)offsetof(OdomFile_t, checksum));

    fp = HAL_FS_Open(NASA_ODOM_FILE, "wb");
    if (fp == HAL_FS_INVALID_HANDLE) {
        HAL_LOG("[Odom] Cannot open %s to save km", NASA_ODOM_FILE);
        return;
    }
    if (HAL_FS_Write(fp, &rec, sizeof(rec)) != (int)sizeof(rec)) {
        HAL_LOG("[Odom] Write %s failed", NASA_ODOM_FILE);
    }
    HAL_FS_Close(fp);
    s_odomSavedKm = km;
}

/** Reload daily km at boot. Skip if the file is corrupt, or the RTC already has time
 *  and the date has changed since save. */
static int PosIsSane(double lat, double lon);

static void OdomFileLoad(void)
{
    union {
        OdomFile_t   v2;
        OdomFileV1_t v1;
    } buf;
    OdomFile_t rec;
    HalFile_t fp;
    int n;
    int ok;
    int today;

    s_bootBridgePending = 0;
    fp = HAL_FS_Open(NASA_ODOM_FILE, "rb");
    if (fp == HAL_FS_INVALID_HANDLE) return;
    memset(&buf, 0, sizeof(buf));
    n = HAL_FS_Read(fp, &buf, sizeof(buf));
    HAL_FS_Close(fp);

    memset(&rec, 0, sizeof(rec));
    if (n == (int)sizeof(OdomFile_t) && buf.v2.magic == ODOM_FILE_MAGIC) {
        rec = buf.v2;
        ok = (rec.checksum == Buffer_GetChecksum((const uint8_t *)&buf.v2,
                                                 (uint32_t)offsetof(OdomFile_t, checksum)));
    } else if (n == (int)sizeof(OdomFileV1_t) && buf.v1.magic == ODOM_FILE_MAGIC_V1) {
        /* Old format: km only, cannot bridge the stretch after reboot */
        rec.mday = buf.v1.mday;
        rec.totalKm = buf.v1.totalKm;
        ok = (buf.v1.checksum == Buffer_GetChecksum((const uint8_t *)&buf.v1,
                                                    (uint32_t)offsetof(OdomFileV1_t, checksum)));
    } else {
        ok = 0;
    }
    if (!ok || !(rec.totalKm >= 0.0 && rec.totalKm <= ODOM_RESTORE_MAX_KM)) {
        HAL_LOG("[Odom] Daily km file invalid, start from 0");
        return;
    }
    /* If the position saved with km (saved more often while moving) is newer than NASA_POS_FILE, use it as
     * the held position: a reboot mid-route does not send a far-away old position */
    if (PosIsSane(rec.lat, rec.lon) && rec.savedSec != 0 && rec.savedSec >= s_posLoadedSec) {
        s_holdLat = rec.lat;
        s_holdLon = rec.lon;
        HAL_LOG("[GNSS/Pos] Last position from km file: %.6f,%.6f", rec.lat, rec.lon);
    }
    today = OdomRtcMday();
    if (today != 0 && rec.mday != 0 && OdomDayDiffers((int)rec.mday, today)) {
        HAL_LOG("[Odom] Saved km belongs to day %d, today %d -> start from 0", (int)rec.mday, today);
        return;
    }
    s_totalKm = rec.totalKm;
    s_odomSavedKm = rec.totalKm;
    if (rec.savedSec != 0 && PosIsSane(rec.lat, rec.lon)) {
        s_bootBridgePending = 1;
        s_bootBridgeLat = rec.lat;
        s_bootBridgeLon = rec.lon;
        s_bootBridgeSec = rec.savedSec;
    }
    HAL_LOG("[Odom] Reloaded daily km after boot: %.3f km (bridge=%d)", rec.totalKm, s_bootBridgePending);
}

/**
 * @brief Save daily km when needed. Called after each GNSS sample.
 *  - Vehicle just switched to stopped: save every change (usually just before ignition off).
 *  - Moving: save when the change is >= ODOM_SAVE_MIN_DELTA_KM and ODOM_SAVE_INTERVAL_SEC has elapsed.
 */
static void OdomPersistPoll(void)
{
    uint32_t now = GetTickNow();
    int moving;
    int justStopped;
    double delta;

    HAL_OS_MutexLock(s_gpsDataMutex);
    moving = s_isMovingNow;
    justStopped = (s_odomSaveWasMoving && !moving);
    s_odomSaveWasMoving = moving;
    delta = fabs(s_totalKm - s_odomSavedKm);

    if (justStopped ? (delta >= ODOM_MIN_DIST_KM)
                    : (delta >= ODOM_SAVE_MIN_DELTA_KM &&
                       (s_odomSaveTick == 0 ||
                        (now - s_odomSaveTick) >= (uint32_t)ODOM_SAVE_INTERVAL_SEC * HAL_TICKS_PER_SEC))) {
        OdomFileWrite(s_totalKm);
        s_odomSaveTick = (now != 0) ? now : 1;
    }
    HAL_OS_MutexUnlock(s_gpsDataMutex);
}

static double CalculateDistanceKm(double lat1, double lon1, double lat2, double lon2);

static int PosIsSane(double lat, double lon)
{
    return (lat >= -90.0 && lat <= 90.0 && lon >= -180.0 && lon <= 180.0 &&
            !(lat == 0.0 && lon == 0.0));
}

/** Write the last valid position to file (overwrite the fixed record, like OdomFileWrite).
 *  Only gnss_task calls this, outside s_gpsDataMutex. */
static void PosFileWrite(double lat, double lon)
{
    PosFile_t rec;
    HalFile_t fp;

    memset(&rec, 0, sizeof(rec));
    rec.magic = POS_FILE_MAGIC;
    rec.savedSec = RtcSeconds();
    rec.lat = lat;
    rec.lon = lon;
    rec.checksum = Buffer_GetChecksum((const uint8_t *)&rec, (uint32_t)offsetof(PosFile_t, checksum));

    fp = HAL_FS_Open(NASA_POS_FILE, "wb");
    if (fp == HAL_FS_INVALID_HANDLE) {
        HAL_LOG("[GNSS/Pos] Cannot open %s to save position", NASA_POS_FILE);
        return;
    }
    if (HAL_FS_Write(fp, &rec, sizeof(rec)) != (int)sizeof(rec)) {
        HAL_LOG("[GNSS/Pos] Write %s failed", NASA_POS_FILE);
    }
    HAL_FS_Close(fp);
    s_posSavedLat = lat;
    s_posSavedLon = lon;
}

/** Reload the last valid position at boot as the held position (if there is no fix yet,
 *  send this position instead of 0,0). Call while holding s_gpsDataMutex. */
static void PosFileLoad(void)
{
    union {
        PosFile_t   v2;
        PosFileV1_t v1;
    } buf;
    PosFile_t rec;
    HalFile_t fp;
    int n;
    int ok;

    s_posLoadedSec = 0;
    fp = HAL_FS_Open(NASA_POS_FILE, "rb");
    if (fp == HAL_FS_INVALID_HANDLE) return;
    memset(&buf, 0, sizeof(buf));
    n = HAL_FS_Read(fp, &buf, sizeof(buf));
    HAL_FS_Close(fp);

    memset(&rec, 0, sizeof(rec));
    if (n == (int)sizeof(PosFile_t) && buf.v2.magic == POS_FILE_MAGIC) {
        rec = buf.v2;
        ok = (rec.checksum == Buffer_GetChecksum((const uint8_t *)&buf.v2,
                                                 (uint32_t)offsetof(PosFile_t, checksum)));
    } else if (n == (int)sizeof(PosFileV1_t) && buf.v1.magic == POS_FILE_MAGIC_V1) {
        rec.lat = buf.v1.lat;
        rec.lon = buf.v1.lon;
        ok = (buf.v1.checksum == Buffer_GetChecksum((const uint8_t *)&buf.v1,
                                                    (uint32_t)offsetof(PosFileV1_t, checksum)));
    } else {
        ok = 0;
    }
    if (!ok || !PosIsSane(rec.lat, rec.lon)) {
        HAL_LOG("[GNSS/Pos] Position file invalid, ignore");
        return;
    }
    s_posLoadedSec = rec.savedSec;
    s_holdLat = rec.lat;
    s_holdLon = rec.lon;
    s_posSavedLat = rec.lat;
    s_posSavedLon = rec.lon;
    HAL_LOG("[GNSS/Pos] Reloaded last position after boot: %.6f,%.6f", rec.lat, rec.lon);
}

/**
 * @brief Save the last valid position when needed. Called after each GNSS sample, outside the lock.
 *  Write only when displacement is >= POS_SAVE_MIN_KM since the last save, and the vehicle is
 *  stopped or POS_SAVE_INTERVAL_SEC has elapsed (while moving).
 */
static void PosPersistPoll(void)
{
    uint32_t now = GetTickNow();
    double lat, lon;
    int moving;

    HAL_OS_MutexLock(s_gpsDataMutex);
    lat = s_holdLat;
    lon = s_holdLon;
    moving = s_isMovingNow;
    HAL_OS_MutexUnlock(s_gpsDataMutex);

    if (s_validFixTick == 0 || !PosIsSane(lat, lon)) return; /* no fix since boot */
    if (PosIsSane(s_posSavedLat, s_posSavedLon) &&
        CalculateDistanceKm(s_posSavedLat, s_posSavedLon, lat, lon) < POS_SAVE_MIN_KM) return;
    if (moving && s_posSaveTick != 0 &&
        (now - s_posSaveTick) < (uint32_t)POS_SAVE_INTERVAL_SEC * HAL_TICKS_PER_SEC) return;

    PosFileWrite(lat, lon);
    s_posSaveTick = (now != 0) ? now : 1;
}

/** Create the GPS data mutex, reload saved daily km and last position. Call before starting gnss_task. */
void GPS_Init(void)
{
    if (s_gpsDataMutex == NULL) {
        HAL_OS_MutexCreate(&s_gpsDataMutex);
    }
    HAL_OS_MutexLock(s_gpsDataMutex);
    PosFileLoad();
    OdomFileLoad(); /* after PosFileLoad: use the position saved with km if it is newer */
    HAL_OS_MutexUnlock(s_gpsDataMutex);
    HAL_GNSS_SetLineCallback(GPS_OnUrcString); /* before HAL_GNSS_UrcListenerStart */
}

void GPS_SetAccOn(int on)
{
    s_accWireOn = on ? 1 : 0;
    if (on) s_accWireSeenOn = 1;
}

/** 1 if tick a is after tick b (handles counter wrap) */
static int TickAfter(uint32_t a, uint32_t b)
{
    return (int32_t)(a - b) > 0;
}

/**
 * @brief Thread-safe copy of GPS data.
 * valid = 1 when there is a fix (>= 5 satellites, with a position) and the last sample is not older
 * than GPS_FIX_STALE_SEC. When valid = 0, lat / lon are taken in this order:
 *  - LBS position if newer than the last valid fix (source = GPS_SRC_LBS);
 *  - last valid position, possibly reloaded from file after boot (GPS_SRC_HOLD);
 *  - 0,0 if there has never been a position (GPS_SRC_NONE).
 * GNSS silent / off (stale sample): speed 0, satellite count 0.
 */
void GPS_Snapshot(GpsSnapshot_t *out)
{
    uint32_t now;
    int fresh;

    if (out == NULL) return;
    HAL_OS_MutexLock(s_gpsDataMutex);
    now = GetTickNow();
    fresh = (s_lastFixTick != 0 &&
             (now - s_lastFixTick) <= (uint32_t)GPS_FIX_STALE_SEC * HAL_TICKS_PER_SEC);
    out->lat        = s_lastLat;
    out->lon        = s_lastLon;
    out->speedKph   = fresh ? s_lastSpeedKph : 0.0;
    out->headingDeg = s_lastHeadingDeg;
    out->satellites = fresh ? s_lastSatellites : 0;
    out->totalKm    = s_totalKm;
    out->fixTick    = s_lastFixTick;
    out->accM       = 0;
    out->valid      = (fresh && out->satellites >= GPS_MIN_SATS_FOR_FIX &&
                       out->lat != 0.0 && out->lon != 0.0);
    if (out->valid) {
        out->source = GPS_SRC_GNSS;
    } else if (s_lbsTick != 0 && (s_validFixTick == 0 || TickAfter(s_lbsTick, s_validFixTick))) {
        out->lat = s_lbsLat;
        out->lon = s_lbsLon;
        out->accM = s_lbsAccM;
        out->source = GPS_SRC_LBS;
    } else {
        out->lat = s_holdLat;
        out->lon = s_holdLon;
        out->source = (s_holdLat == 0.0 && s_holdLon == 0.0) ? GPS_SRC_NONE : GPS_SRC_HOLD;
    }
    HAL_OS_MutexUnlock(s_gpsDataMutex);
}

/** Zero daily km (called on date change) and save immediately */
void GPS_ResetOdometer(void)
{
    HAL_OS_MutexLock(s_gpsDataMutex);
    s_totalKm = 0.0;
    s_prevLat = 0.0;
    s_prevLon = 0.0;
    s_bootBridgePending = 0; /* bridge stretch belongs to the previous day */
    OdomFileWrite(0.0);
    HAL_OS_MutexUnlock(s_gpsDataMutex);
}

int GPS_GetSatellitesCount(void)
{
    int val;
    HAL_OS_MutexLock(s_gpsDataMutex);
    val = s_lastSatellites;
    HAL_OS_MutexUnlock(s_gpsDataMutex);
    return val;
}

double GPS_GetTotalKm(void)
{
    double val;
    HAL_OS_MutexLock(s_gpsDataMutex);
    val = s_totalKm;
    HAL_OS_MutexUnlock(s_gpsDataMutex);
    return val;
}

/** 1 = moving (noise filtered), 0 = stopped / parked */
int GPS_IsMoving(void)
{
    return s_isMovingNow;
}

/** 1 = parked */
int GPS_IsParked(void)
{
    return s_isParkedNow;
}

/* ============================== Calculations ============================== */

/** Haversine distance (km) */
static double CalculateDistanceKm(double lat1, double lon1, double lat2, double lon2)
{
    double dLat = (lat2 - lat1) * RAD_PER_DEG;
    double dLon = (lon2 - lon1) * RAD_PER_DEG;
    double rlat1 = lat1 * RAD_PER_DEG;
    double rlat2 = lat2 * RAD_PER_DEG;

    double sinDLat = sin(dLat * 0.5);
    double sinDLon = sin(dLon * 0.5);
    double a = sinDLat * sinDLat
             + cos(rlat1) * cos(rlat2) * sinDLon * sinDLon;

    if (a > 1.0) a = 1.0;
    return EARTH_RADIUS_KM * 2.0 * asin(sqrt(a));
}

/**
 * @brief 1 = ACC wire reports off and that report is trusted under accMode.
 * Trust ACC OFF from the wire only after the pin has been read. accMode 2 (wired +
 * unwired): an unwired vehicle always reports OFF (pulled up), so use
 * ACC OFF only after the wire has reported ON; otherwise follow speed as in accMode 0.
 */
static int WireAccOff(void)
{
    int accMode = CFG_GetAccMode();

    if (s_accWireOn != 0) return 0;
    if (accMode == 1) return 1;
    if (accMode == 2) return s_accWireSeenOn;
    return 0;
}

/**
 * @brief Sample trusted enough to count as "over the speed threshold" while stopped / parked:
 *        enough satellites, has a position, HDOP not above MOVING_START_MAX_HDOP (HDOP 0 =
 *        URC did not report -> treat as good). MOVING_START_MAX_HDOP <= 0: no filter.
 */
static int StartSampleOk(const GnssSample_t *s)
{
    if (MOVING_START_MAX_HDOP <= 0.0) return 1;
    if (s->satellites < GPS_MIN_SATS_FOR_FIX || (s->lat == 0.0 && s->lon == 0.0)) return 0;
    if (s->hdop > 0.0 && s->hdop > MOVING_START_MAX_HDOP) return 0;
    return 1;
}

/**
 * @brief Filter moving / stopped / coasting after ACC off / parked, against GPS speed noise.
 * @return 1 = moving.
 */
static int FilterMovingStatus(const GnssSample_t *s)
{
    static uint32_t s_speedAboveThresholdTick = 0;
    static uint32_t s_speedBelowThresholdTick = 0;
    static uint32_t s_parkTimeoutStartTick = 0;
    static int      s_dispRun = 0;          /* consecutive samples far enough from the anchor (step 2) */
    static uint32_t s_dispRejectLogTick = 0; /* last log of "high speed but has not left the spot" */
    uint32_t now = GetTickNow();
    double thresh = (double)CFG_GetSpeedThresh();
    double speed = s->speedKph;
    double lat = s->lat;
    double lon = s->lon;
    int wireAccOff;

    if (thresh <= 0.0) thresh = 3.0;
    s_sampleAboveThresh = (speed > thresh) ? 1 : 0;
    wireAccOff = WireAccOff();

    /* 1. ACC wire off (accMode 1 or 2) */
    if (wireAccOff) {
        /* Stop adding to the odometer immediately */
        s_isMovingNow = 0;
        s_speedAboveThresholdTick = 0;
        /* Step 2 stop / park counters must restart when ACC turns ON again */
        s_speedBelowThresholdTick = 0;
        s_parkTimeoutStartTick = 0;

        if (s_isParkedNow) {
            /* Parked, ACC off: noise speed does not drop the anchor. Leave
             * only when the vehicle is actually moved far from the anchor (tow / haul). */
            if (speed > thresh && lat != 0.0 && lon != 0.0 &&
                !(s_anchorLat == 0.0 && s_anchorLon == 0.0) &&
                CalculateDistanceKm(s_anchorLat, s_anchorLon, lat, lon) >= PARKED_ACC_OFF_MIN_DISPLACEMENT_KM) {
                s_isParkedNow = 0;
                s_isCoastingToPark = 1;
            }
        } else if (speed <= thresh) {
            /* Vehicle has fully stopped -> parked */
            s_isCoastingToPark = 0;
            s_isParkedNow = 1;
        } else {
            /* Vehicle is still coasting by inertia */
            s_isCoastingToPark = 1;
            s_isParkedNow = 0;
        }
    } else if (s_isCoastingToPark) {
        /* ACC turns back on while coasting (voltage dip / chatter) -> cancel park */
        s_isCoastingToPark = 0;
        s_isMovingNow = (speed > thresh) ? 1 : 0;
        s_isParkedNow = 0;
    }

    /* 2. Not yet parked: confirm moving / stopped over time, fall back to park after 600 s.
     *    While stopped (ACC on, red light / idling) noise speed is not enough: the sample
     *    must be good (StartSampleOk) and the vehicle must actually leave the anchor. */
    if (!s_isParkedNow && !s_isCoastingToPark) {
        if (speed > thresh && (s_isMovingNow || StartSampleOk(s))) {
            int far = 1;
            double distKm = -1.0;

            s_speedBelowThresholdTick = 0;
            s_parkTimeoutStartTick = 0;
            if (!s_isMovingNow && MOVING_ACC_ON_MIN_DISPLACEMENT_KM > 0.0 &&
                !(s_anchorLat == 0.0 && s_anchorLon == 0.0)) {
                /* Anchor present: measure displacement; no anchor (never fixed while stopped) then speed only */
                distKm = (lat == 0.0 && lon == 0.0) ? 0.0 : CalculateDistanceKm(s_anchorLat, s_anchorLon, lat, lon);
                far = (distKm >= MOVING_ACC_ON_MIN_DISPLACEMENT_KM);
            }
            s_dispRun = far ? (s_dispRun + 1) : 0;
            if (s_speedAboveThresholdTick == 0) {
                s_speedAboveThresholdTick = now;
            } else if ((now - s_speedAboveThresholdTick) >= (MOVING_CONFIRM_SEC * HAL_TICKS_PER_SEC)) {
                if (s_isMovingNow || distKm < 0.0 || s_dispRun >= MOVING_DISP_CONFIRM_SAMPLES) {
                    if (!s_isMovingNow && distKm >= 0.0) {
                        HAL_LOG("[GNSS/Move] start: %.1fkm/h, %.0fm from anchor", speed, distKm * 1000.0);
                    }
                    s_isMovingNow = 1;
                } else if (s_dispRejectLogTick == 0 ||
                           (now - s_dispRejectLogTick) >= (uint32_t)(60 * HAL_TICKS_PER_SEC)) {
                    s_dispRejectLogTick = (now != 0) ? now : 1;
                    HAL_LOG("[GNSS/Move] speed noise? %.1fkm/h for %lus but only %.0fm from anchor -> stay stopped",
                            speed, (unsigned long)((now - s_speedAboveThresholdTick) / HAL_TICKS_PER_SEC),
                            distKm * 1000.0);
                }
            }
        } else if (speed > thresh) {
            /* Stopped, bad sample (high HDOP / few satellites): do not count as over
             * threshold, and do not cancel the stop / park count */
            s_speedAboveThresholdTick = 0;
            s_dispRun = 0;
        } else {
            s_dispRun = 0;
            s_speedAboveThresholdTick = 0;
            if (s_speedBelowThresholdTick == 0) {
                s_speedBelowThresholdTick = now;
            } else if ((now - s_speedBelowThresholdTick) >= (STOPPED_CONFIRM_SEC * HAL_TICKS_PER_SEC)) {
                s_isMovingNow = 0;
            }

            if (s_parkTimeoutStartTick == 0) {
                s_parkTimeoutStartTick = now;
            } else if ((now - s_parkTimeoutStartTick) >= (PARKED_CONFIRM_SEC * HAL_TICKS_PER_SEC)) {
                s_isParkedNow = 1;
                s_isMovingNow = 0;
                /* Do not leave the old timestamp: otherwise the first slow sample after
                 * leaving park would put the vehicle back to PARKED immediately */
                s_speedBelowThresholdTick = 0;
                s_parkTimeoutStartTick = 0;
            }
        }
    }

    /* 3. Parked -> moving: over threshold long enough and already left the anchor by >= 15 m */
    if (s_isParkedNow) {
        s_isMovingNow = 0;
        s_dispRun = 0;
        if (speed > thresh && StartSampleOk(s)) {
            if (s_speedAboveThresholdTick == 0) {
                s_speedAboveThresholdTick = now;
            } else if ((now - s_speedAboveThresholdTick) >= (MOVING_CONFIRM_SEC * HAL_TICKS_PER_SEC)) {
                if (s_anchorLat == 0.0 && s_anchorLon == 0.0) {
                    s_isParkedNow = 0;
                    s_isMovingNow = 1;
                } else if (lat != 0.0 && lon != 0.0 &&
                           CalculateDistanceKm(s_anchorLat, s_anchorLon, lat, lon) >= MOVING_MIN_DISPLACEMENT_KM) {
                    s_isParkedNow = 0;
                    s_isMovingNow = 1;
                }
            }
        } else {
            s_speedAboveThresholdTick = 0;
        }
    }

    return s_isMovingNow;
}

/**
 * @brief Stationary / parked anchor. Call while holding s_gpsDataMutex, after writing
 *        s_lastLat / s_lastLon of the new sample.
 *
 * The anchor is the average of good samples while stationary, not the first
 * sample: a single urban sample can be 30-40 m off and previously kept that
 * offset for the whole park. High-HDOP samples or samples that jump far from the average are dropped. Anchor also when
 * the vehicle is stopped with ACC on (red light, idling), except while coasting after ACC off.
 */
static void ApplyStationaryAnchor(int isMoving)
{
    double rawLat = s_lastLat;
    double rawLon = s_lastLon;
    int good;

    if (s_lastSatellites < GPS_MIN_SATS_FOR_FIX || (rawLat == 0.0 && rawLon == 0.0)) {
        return; /* no fix -- do not touch the anchor */
    }
    if (!(s_isParkedNow || (!isMoving && !s_isCoastingToPark))) {
        if (s_anchorN > 0) {
            HAL_LOG("[GNSS/Anchor] release (n=%d)", s_anchorN);
        }
        s_anchorLat = 0.0;
        s_anchorLon = 0.0;
        s_anchorN = 0;
        s_anchorGood = 0;
        s_anchorRejectRun = 0;
        return;
    }

    /* HDOP 0 = unknown -> treat as a good sample */
    good = (s_lastHdop <= 0.0 || s_lastHdop <= ANCHOR_MAX_HDOP) && !s_sampleAboveThresh;

    if (s_anchorN == 0 || (!s_anchorGood && good)) {
        /* Start anchoring; if the current anchor is based on bad samples, replace it with the first good sample */
        s_anchorSumLat = rawLat;
        s_anchorSumLon = rawLon;
        s_anchorN = 1;
        s_anchorGood = good;
        s_anchorRejectRun = 0;
        HAL_LOG("[GNSS/Anchor] start lat=%.6f lon=%.6f hdop=%.1f", rawLat, rawLon, s_lastHdop);
    } else if (good && s_anchorN < ANCHOR_MAX_SAMPLES) {
        double meanLat = s_anchorSumLat / s_anchorN;
        double meanLon = s_anchorSumLon / s_anchorN;
        /* The first few samples are not trusted enough to reject; after that drop samples that jump far (multipath) */
        if (s_anchorN >= ANCHOR_MIN_SAMPLES_FOR_REJECT &&
            CalculateDistanceKm(meanLat, meanLon, rawLat, rawLon) > ANCHOR_OUTLIER_KM) {
            /* Consecutive rejects = the first few samples (while the receiver is not stable) pulled
             * the average off: rebuild the anchor from the current sample */
            if (++s_anchorRejectRun >= ANCHOR_RESTART_REJECTS) {
                HAL_LOG("[GNSS/Anchor] %d samples off mean, restart (n=%d)",
                        s_anchorRejectRun, s_anchorN);
                s_anchorSumLat = rawLat;
                s_anchorSumLon = rawLon;
                s_anchorN = 1;
                s_anchorRejectRun = 0;
            }
        } else {
            s_anchorRejectRun = 0;
            s_anchorSumLat += rawLat;
            s_anchorSumLon += rawLon;
            s_anchorN++;
            if ((s_anchorN % 60) == 0) {
                HAL_LOG("[GNSS/Anchor] n=%d lat=%.6f lon=%.6f",
                        s_anchorN, s_anchorSumLat / s_anchorN, s_anchorSumLon / s_anchorN);
            }
        }
    }

    s_anchorLat = s_anchorSumLat / s_anchorN;
    s_anchorLon = s_anchorSumLon / s_anchorN;
    s_lastLat = s_anchorLat;
    s_lastLon = s_anchorLon;
}

/**
 * @brief Add daily km. Call while holding s_gpsDataMutex, after writing the satellite count.
 *
 *  - Stationary: do not add (avoid phantom km from noise), only move the reference point.
 *  - Drop a jump longer than the allowed speed over the elapsed time.
 *  - Short GPS loss: when GPS returns, bridge from the old reference point. Moving /
 *    stopped state is not updated during GPS loss and needs a few seconds to confirm again, so
 *    the first sample after GPS returns is judged by displacement: if displacement exceeds ODOM_MAX_STATIONARY_KM
 *    the vehicle actually moved during GPS loss (leaving a garage, ACC off right after
 *    exiting), still bridge even if currently reporting stopped.
 *  - GPS lost longer than ODOM_GPS_LOSS_TIMEOUT_SEC: drop the reference point, do not bridge.
 */
/**
 * @brief First fix after boot: add the stretch from the position saved with km to this
 *        fix (driving after the last save + driving during reboot), if
 *        the RTC time difference is <= ODOM_BOOT_BRIDGE_MAX_SEC, displacement exceeds
 *        ODOM_MAX_STATIONARY_KM (drop parked noise) and average speed is not above
 *        ODOM_BOOT_BRIDGE_MAX_KPH. Call while holding s_gpsDataMutex.
 */
static void BootBridgeOdometer(double newLat, double newLon)
{
    uint32_t nowSec = RtcSeconds();
    uint32_t elapsed;
    double dist, maxDist;

    s_bootBridgePending = 0;
    if (nowSec == 0 || nowSec < s_bootBridgeSec) {
        HAL_LOG("[Odom] Boot: RTC has no time, do not bridge km");
        return;
    }
    elapsed = nowSec - s_bootBridgeSec;
    dist = CalculateDistanceKm(s_bootBridgeLat, s_bootBridgeLon, newLat, newLon);
    if (elapsed > (uint32_t)ODOM_BOOT_BRIDGE_MAX_SEC) {
        HAL_LOG("[Odom] Boot: last save was %lus ago, do not bridge km", (unsigned long)elapsed);
        return;
    }
    if (elapsed < 1) elapsed = 1;
    maxDist = (double)ODOM_BOOT_BRIDGE_MAX_KPH / 3.6 * (double)elapsed / 1000.0;
    if (dist < ODOM_MAX_STATIONARY_KM) {
        return; /* stationary / position noise */
    }
    if (dist > maxDist) {
        HAL_LOG("[Odom] Boot: skip bridge %.0fm in %lus (exceeds allowed speed)",
                dist * 1000.0, (unsigned long)elapsed);
        return;
    }
    s_totalKm += dist;
    HAL_LOG("[Odom] Boot: bridge km from saved position +%.0fm (%lus)",
            dist * 1000.0, (unsigned long)elapsed);
}

static void UpdateOdometer(double newLat, double newLon)
{
    uint32_t now = GetTickNow();
    int wasGpsLoss;

    if (s_lastSatellites < GPS_MIN_SATS_FOR_FIX || newLat == 0.0 || newLon == 0.0) {
        if (s_gpsLossStartTick == 0) {
            s_gpsLossStartTick = (now != 0) ? now : 1;
        } else if (!s_odomRefDropped &&
                   (now - s_gpsLossStartTick) >= (uint32_t)ODOM_GPS_LOSS_TIMEOUT_SEC * HAL_TICKS_PER_SEC) {
            /* This comparison used to be missing: the reference point was dropped from the second
             * GPS-loss sample (lost km across a short bridge / tunnel) and logged every second */
            HAL_LOG("[Odom] GPS lost for %ds -> drop odometer reference", ODOM_GPS_LOSS_TIMEOUT_SEC);
            s_prevLat = 0.0;
            s_prevLon = 0.0;
            s_odomRefDropped = 1;
        }
        return;
    }

    wasGpsLoss = (s_gpsLossStartTick != 0);
    s_gpsLossStartTick = 0;
    s_odomRefDropped = 0;

    if (s_bootBridgePending) {
        BootBridgeOdometer(newLat, newLon);
    }

    if (!s_isMovingNow && !wasGpsLoss) {
        /* Stationary: the reference is the anchor (if any) instead of the raw sample, so when
         * FilterMovingStatus confirms moving (already left the anchor by >= 15-20 m) the stretch from
         * the stop point to there is still added, and km is not lost on each departure */
        if (!(s_anchorLat == 0.0 && s_anchorLon == 0.0)) {
            s_prevLat = s_anchorLat;
            s_prevLon = s_anchorLon;
        } else {
            s_prevLat = newLat;
            s_prevLon = newLon;
        }
        s_prevOdomTick = now;
        return;
    }

    if (s_prevLat != 0.0 && s_prevLon != 0.0) {
        double dist = CalculateDistanceKm(s_prevLat, s_prevLon, newLat, newLon);
        double elapsedSec = (s_prevOdomTick != 0 && now > s_prevOdomTick)
                                ? (double)(now - s_prevOdomTick) / HAL_TICKS_PER_SEC
                                : 1.0;
        double calcSpeed;
        double maxDist;

        if (elapsedSec < 1.0) elapsedSec = 1.0;
        calcSpeed = (s_lastSpeedKph < (double)ODOM_JUMP_MIN_CALC_SPEED_KPH)
                        ? (double)ODOM_JUMP_MIN_CALC_SPEED_KPH
                        : s_lastSpeedKph;
        maxDist = (calcSpeed / 3.6) * elapsedSec * ODOM_MAX_JUMP_FACTOR / 1000.0;
        if (maxDist < ODOM_MAX_STATIONARY_KM) maxDist = ODOM_MAX_STATIONARY_KM;

        if (!s_isMovingNow && dist < ODOM_MAX_STATIONARY_KM) {
            /* GPS back while stopped, small displacement: position noise, do not add */
        } else if (dist >= ODOM_MIN_DIST_KM && dist <= maxDist) {
            s_totalKm += dist;
            if (wasGpsLoss) {
                HAL_LOG("[Odom] Bridged after short GPS loss (%.1fs): +%.1fm",
                        elapsedSec, dist * 1000.0);
            }
        } else if (dist > maxDist) {
            HAL_LOG("[Odom] Jump filtered: %.1fm > max %.1fm (speed=%.1fkph, elapsed=%.1fs)",
                    dist * 1000.0, maxDist * 1000.0, s_lastSpeedKph, elapsedSec);
        }
    }

    s_prevLat = newLat;
    s_prevLon = newLon;
    s_prevOdomTick = now;
}

/**
 * @brief Debug log: time-to-fix after power-on, loss / recovery of fix, fix after
 *        AGPS, periodic status ([GNSS/Stat]). Called after each sample, outside the lock.
 */
static void GpsDebugOnSample(void)
{
#if GNSS_DEBUG
    static int      s_hadFix = -1;      /* -1 = no sample yet */
    static int      s_everFix = 0;
    static uint32_t s_fixChangeTick = 0;
    static uint32_t s_statTick = 0;
    uint32_t now = GetTickNow();
    int hasFix, sats, anchorN;
    int satSys[4];
    double hdop, lat, lon, spd;

    HAL_OS_MutexLock(s_gpsDataMutex);
    sats = s_lastSatellites;
    memcpy(satSys, s_satSys, sizeof(satSys));
    hdop = s_lastHdop;
    lat = s_lastLat;
    lon = s_lastLon;
    spd = s_lastSpeedKph;
    anchorN = s_anchorN;
    HAL_OS_MutexUnlock(s_gpsDataMutex);
    hasFix = (sats >= GPS_MIN_SATS_FOR_FIX && !(lat == 0.0 && lon == 0.0));

    if (hasFix != s_hadFix) {
        if (hasFix) {
            if (!s_everFix) {
                HAL_LOG("[GNSS/Dbg] first fix %lus after boot (sats=%d hdop=%.1f)",
                        (unsigned long)(now / HAL_TICKS_PER_SEC), sats, hdop);
                s_everFix = 1;
            } else {
                HAL_LOG("[GNSS/Dbg] fix regained after %lus without fix (sats=%d hdop=%.1f)",
                        (unsigned long)((now - s_fixChangeTick) / HAL_TICKS_PER_SEC), sats, hdop);
            }
            if (s_agpsReqTick != 0) {
                HAL_LOG("[GNSS/AGPS] fix %lus after AGPS request",
                        (unsigned long)((now - s_agpsReqTick) / HAL_TICKS_PER_SEC));
                s_agpsReqTick = 0;
            }
        } else if (s_hadFix == 1) {
            HAL_LOG("[GNSS/Dbg] fix lost (sats=%d hdop=%.1f)", sats, hdop);
        }
        s_hadFix = hasFix;
        s_fixChangeTick = now;
    }

    if (s_statTick == 0 || (now - s_statTick) >= (uint32_t)GNSS_DEBUG_STATUS_SEC * HAL_TICKS_PER_SEC) {
        s_statTick = now;
        HAL_LOG("[GNSS/Stat] fix=%d sats=%d (GPS %d GLO %d GAL %d BDS %d) hdop=%.1f spd=%.1f "
                "moving=%d parked=%d coast=%d accWire=%d anchorN=%d lat=%.6f lon=%.6f",
                hasFix, sats, satSys[0], satSys[1], satSys[2], satSys[3], hdop, spd,
                s_isMovingNow, s_isParkedNow, s_isCoastingToPark, s_accWireOn, anchorN, lat, lon);
    }
#endif
}

/* ============================== Apply GNSS sample ========================= */

/** Apply a sample with a position (may be under 5 satellites) -- the only path that writes GPS data */
static void ApplySample(const GnssSample_t *s)
{
    /* Filter moving / stopped first, outside the lock (reads config) */
    int isMoving = FilterMovingStatus(s);

    HAL_OS_MutexLock(s_gpsDataMutex);
    s_lastSatellites = s->satellites;
    memcpy(s_satSys, s->satSys, sizeof(s_satSys));
    s_lastHdop = s->hdop;
    s_lastLat = s->lat;
    s_lastLon = s->lon;
    if (isMoving) {
        s_lastSpeedKph = s->speedKph;
        s_lastHeadingDeg = s->headingDeg;
    } else {
        s_lastSpeedKph = 0.0;
    }
    s_lastFixTick = GetTickNow();
    if (s_lastSatellites < GPS_MIN_SATS_FOR_FIX) {
        s_lastLat = 0.0;
        s_lastLon = 0.0;
    }

    UpdateOdometer(s->lat, s->lon);
    ApplyStationaryAnchor(isMoving);
    if (s_lastSatellites >= GPS_MIN_SATS_FOR_FIX && s_lastLat != 0.0 && s_lastLon != 0.0) {
        /* Held position when GPS is lost: after the anchor, so park keeps the anchor */
        s_holdLat = s_lastLat;
        s_holdLon = s_lastLon;
        s_validFixTick = (s_lastFixTick != 0) ? s_lastFixTick : 1;
        if (s_lbsTick != 0) {
            HAL_LOG("[GNSS/LBS] GPS fix back -> drop LBS position");
            s_lbsTick = 0;
        }
    }
    HAL_OS_MutexUnlock(s_gpsDataMutex);

    OdomPersistPoll();
    PosPersistPoll();
    GpsDebugOnSample();
}

/** Apply a "no fix" line (empty +CGNSSINFO / +CGPSINFO) */
static void ApplyNoFix(void)
{
    HAL_OS_MutexLock(s_gpsDataMutex);
    s_lastSatellites = 0;
    memset(s_satSys, 0, sizeof(s_satSys));
    s_lastHdop = 0.0;
    s_lastLat = 0.0;
    s_lastLon = 0.0;
    s_lastSpeedKph = 0.0;
    UpdateOdometer(0.0, 0.0); /* count GPS-loss time for the odometer */
    HAL_OS_MutexUnlock(s_gpsDataMutex);

    GpsDebugOnSample();
}

/* ============================== Parse URC ================================= */

/** Split the string on commas in place on the buffer. @return field count */
static int SplitCommaInPlace(char *line, char **fields, int maxFields)
{
    int n = 0;
    char *ptr = line;

    if (!line || !fields || maxFields <= 0) return 0;
    while (n < maxFields) {
        fields[n++] = ptr;
        ptr = strchr(ptr, ',');
        if (!ptr) break;
        *ptr++ = '\0';
    }
    return n;
}

/** 1 if every field is empty ("no fix" URC line: ",,,,,,") */
static int AllFieldsEmpty(char **fields, int nf)
{
    int i;
    for (i = 0; i < nf; i++) {
        const char *f = fields[i];
        while (*f == ' ' || *f == '\r' || *f == '\n') f++;
        if (*f != '\0') return 0;
    }
    return 1;
}

/** ddmm.mmmm (NMEA) -> decimal degrees */
static double NmeaToDegrees(const char *field)
{
    double raw = strtod(field, NULL);
    return (int)(raw / 100.0) + (fmod(raw, 100.0) / 60.0);
}

/**
 * @brief +CGNSSINFO: <mode>,<GPS-SVs>,[<GLONASS-SVs>],[<GALILEO-SVs>],[<BEIDOU-SVs>],
 *        <lat>,<N/S>,<lon>,<E/W>,<date>,<UTC>,<alt>,<speed>,<course>,<PDOP>,<HDOP>,<VDOP>
 *        Satellite-count field layout varies by firmware, so find the N/S position.
 * @return 1 if this is a +CGNSSINFO line (including no fix), 0 if not.
 */
static int TryParseCgnssInfoUrc(const char *gpsUrc)
{
    const char *hdr = strstr(gpsUrc, "+CGNSSINFO:");
    char buf[256];
    char *fields[20];
    GnssSample_t s;
    size_t len;
    int nf;
    int ns_idx = -1;
    int i;

    if (!hdr) return 0;

    len = strlen(hdr + 11);
    if (len >= sizeof(buf)) len = sizeof(buf) - 1;
    memcpy(buf, hdr + 11, len);
    buf[len] = '\0';

    nf = SplitCommaInPlace(buf, fields, 20);
    /* A no-fix line may be short (nf < 13) or full-length but empty depending on
     * firmware; both must count GPS-loss time for the odometer */
    if (nf < 13 || AllFieldsEmpty(fields, nf)) {
        static uint32_t lastNoFixLogTick = 0;
        uint32_t now = GetTickNow();
        ApplyNoFix();
        if (lastNoFixLogTick == 0 || (now - lastNoFixLogTick) >= (uint32_t)(5 * HAL_TICKS_PER_SEC)) {
            lastNoFixLogTick = now;
            HAL_LOG("[GNSS] No fix (nf=%d)", nf);
        }
        return 1;
    }

    for (i = 3; i < 7 && i < nf; i++) {
        if (fields[i][0] == 'N' || fields[i][0] == 'S') { ns_idx = i; break; }
    }
    if (ns_idx == -1 || ns_idx + 4 >= nf) return 0;

    memset(&s, 0, sizeof(s));
    /* Sum satellites of every constellation (fields between <mode> and <lat>) */
    for (i = 1; i < ns_idx - 1; i++) {
        int n = (fields[i][0] != '\0') ? atoi(fields[i]) : 0;
        s.satellites += n;
        if (i - 1 < 4) s.satSys[i - 1] = n;
    }

    s.lat = NmeaToDegrees(fields[ns_idx - 1]);
    s.lon = NmeaToDegrees(fields[ns_idx + 1]);
    if (fields[ns_idx][0] == 'S') s.lat = -s.lat;
    if (fields[ns_idx + 2][0] == 'W') s.lon = -s.lon;
    s.speedKph   = (ns_idx + 6 < nf) ? strtod(fields[ns_idx + 6], NULL) * KNOTS_TO_KMH : 0.0;
    s.headingDeg = (ns_idx + 7 < nf) ? strtod(fields[ns_idx + 7], NULL) : 0.0;
    s.hdop       = (ns_idx + 9 < nf && fields[ns_idx + 9][0] != '\0')
                       ? strtod(fields[ns_idx + 9], NULL) : 0.0;

    ApplySample(&s);

    if (fields[ns_idx + 3][0] != '\0' && fields[ns_idx + 4][0] != '\0') {
        HalDateTime_t utc = {0};
        if (ParseDateTimeFromUrcTokens(fields[ns_idx + 3], fields[ns_idx + 4], &utc))
            StoreGnssUtcTime(&utc);
    }
    return 1;
}

/**
 * @brief +CGPSINFO: <lat>,<N/S>,<lon>,<E/W>,<date>,<UTC>,<alt>,<speed>,<course>,<sats>
 *        (GPS-only URC form, when enabled with sAPI_GpsInfoGet; no HDOP).
 * @return 1 if parsed, 0 if not this line / bad format.
 */
static int TryParseCgpsInfoUrc(const char *gpsUrc)
{
    const char *hdr = strstr(gpsUrc, "+CGPSINFO:");
    char buf[256];
    char *fields[16];
    GnssSample_t s;
    HalDateTime_t utc = {0};
    int nf;

    if (!hdr) return 0;

    strncpy(buf, hdr + 10, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';

    nf = SplitCommaInPlace(buf, fields, 16);
    if (AllFieldsEmpty(fields, nf)) {
        ApplyNoFix();
        return 1;
    }
    if (nf < 8 || fields[0][0] == '\0' || fields[2][0] == '\0') return 0;
    if (!ParseDateTimeFromUrcTokens(fields[4], fields[5], &utc)) return 0;

    memset(&s, 0, sizeof(s));
    s.lat = NmeaToDegrees(fields[0]);
    s.lon = NmeaToDegrees(fields[2]);
    if (fields[1][0] == 'S' || fields[1][0] == 's') s.lat = -s.lat;
    if (fields[3][0] == 'W' || fields[3][0] == 'w') s.lon = -s.lon;
    s.speedKph   = strtod(fields[7], NULL) * KNOTS_TO_KMH;
    s.headingDeg = (nf > 8) ? strtod(fields[8], NULL) : 0.0;
    s.satellites = (nf > 9) ? atoi(fields[9]) : 0;
    s.satSys[0]  = s.satellites; /* GPS only */

    ApplySample(&s);
    StoreGnssUtcTime(&utc);
    return 1;
}

/** Find the ",ddmmyy,hhmmss" pair in any URC line to get UTC time */
static int TryParseGnssDateTimeFromUrc(const char *gpsUrc, HalDateTime_t *out)
{
    const char *p;
    size_t len;
    size_t i;

    if ((gpsUrc == NULL) || (out == NULL)) return 0;
    len = strlen(gpsUrc);
    for (i = 0; i + 13 < len; i++) {
        p = gpsUrc + i;
        if ((p[0] == ',') &&
            IsDigitChar(p[1]) && IsDigitChar(p[2]) && IsDigitChar(p[3]) &&
            IsDigitChar(p[4]) && IsDigitChar(p[5]) && IsDigitChar(p[6]) &&
            (p[7] == ',') &&
            IsDigitChar(p[8]) && IsDigitChar(p[9]) && IsDigitChar(p[10]) &&
            IsDigitChar(p[11]) && IsDigitChar(p[12]) && IsDigitChar(p[13])) {
            if (ParseDateTimeFromUrcTokens(p + 1, p + 8, out)) return 1;
        }
    }
    return 0;
}

/**
 * @brief Receive one GNSS URC line from gnss_task.
 *
 * Only +CGNSSINFO and +CGPSINFO are used as position. Other lines are only scanned for
 * UTC time: the old fallback coordinate parser treated any two numbers in ±90 / ±180 as
 * latitude / longitude and kept the previous satellite count, so it could accept a wrong position.
 */
void GPS_OnUrcString(const char *gpsUrc)
{
    HalDateTime_t utc = {0};

    if (gpsUrc == NULL) return;

    if (TryParseCgnssInfoUrc(gpsUrc) || TryParseCgpsInfoUrc(gpsUrc)) {
        if (!s_hasGnssTime && TryParseGnssDateTimeFromUrc(gpsUrc, &utc))
            StoreGnssUtcTime(&utc);
        return;
    }

    if (TryParseGnssDateTimeFromUrc(gpsUrc, &utc))
        StoreGnssUtcTime(&utc);
}

/* ============================== AGPS ====================================== */

/**
 * @brief Download AGPS data when there is network but satellites are not acquired. Called every loop
 *        while a Server session is open.
 *
 * Per the A76xx GNSS Application Note: system time must be valid before download, and
 * do not call more than 12 times / day (calling too often can hang the system), so each call
 * is at least AGPS_MIN_INTERVAL_SEC apart.
 */
void GPS_AgpsPoll(void)
{
#if AGPS_ENABLE
    static int      s_agpsDone = 0;
    static uint32_t s_agpsLastTick = 0;
    static const char *s_lastReason = NULL;
    static uint32_t s_reasonLogTick = 0;
    const char *reason = NULL;
    uint32_t now = GetTickNow();
    HalDateTime_t rtc;
    int hasFix;
    int sats;
    char why[64];

    HAL_OS_MutexLock(s_gpsDataMutex);
    sats = s_lastSatellites;
    hasFix = (sats >= GPS_MIN_SATS_FOR_FIX && !(s_lastLat == 0.0 && s_lastLon == 0.0));
    HAL_OS_MutexUnlock(s_gpsDataMutex);
    if (hasFix) {
        s_lastReason = NULL;
        return;
    }

    /* Reason AGPS has not been downloaded (debug only, printed when the reason changes or every 30 s) */
    if (now < (uint32_t)AGPS_NO_FIX_WAIT_SEC * HAL_TICKS_PER_SEC) {
        reason = "wait";
        snprintf(why, sizeof(why), "uptime %lus < %ds",
                 (unsigned long)(now / HAL_TICKS_PER_SEC), AGPS_NO_FIX_WAIT_SEC);
    } else if (s_agpsDone &&
               (now - s_agpsLastTick) < (uint32_t)AGPS_MIN_INTERVAL_SEC * HAL_TICKS_PER_SEC) {
        reason = "interval";
        snprintf(why, sizeof(why), "next AGPS in %lus",
                 (unsigned long)(AGPS_MIN_INTERVAL_SEC - (now - s_agpsLastTick) / HAL_TICKS_PER_SEC));
    } else if (HAL_GNSS_GetRtc(&rtc) != 0 || rtc.tm_year < 2020 || rtc.tm_year > 2100) {
        reason = "time";
        snprintf(why, sizeof(why), "system time invalid (year %d), no NITZ/NTP yet", (int)rtc.tm_year);
    } else if (HAL_GNSS_AgpsRequest() == 0) {
        s_agpsDone = 1;
        s_agpsLastTick = now;
        s_agpsReqTick = (now == 0) ? 1 : now;
        s_lastReason = NULL;
        HAL_LOG("[GNSS/AGPS] no fix after %lus, request AGPS (sats=%d)",
                (unsigned long)(now / HAL_TICKS_PER_SEC), sats);
        return;
    } else {
        reason = "busy";
        snprintf(why, sizeof(why), "GNSS off or AGPS still running");
    }

#if GNSS_DEBUG
    if (reason != s_lastReason ||
        (now - s_reasonLogTick) >= (uint32_t)GNSS_DEBUG_STATUS_SEC * HAL_TICKS_PER_SEC) {
        HAL_LOG("[GNSS/AGPS] skip: %s", why);
        s_reasonLogTick = now;
    }
#endif
    s_lastReason = reason;
#endif
}

/* ============================== LBS ======================================= */

/**
 * @brief Query cell-tower location (LBS) when GPS is lost. Called every loop while
 *        a Server session is open (not called while sleeping).
 *
 * Query only when fix has been lost for >= LBS_NO_FIX_WAIT_SEC and: there is no position yet (boot
 * in a tunnel, position file corrupt), or the vehicle is moving / ACC is on (the held position
 * may be stale). If the vehicle is parked and ACC is off, keep the last GPS position and do not query. An LBS
 * position is only for reporting location: it does not add odometer, does not change moving / stopped state, and is dropped
 * as soon as GPS fix returns (ApplySample).
 */
void GPS_LbsPoll(void)
{
#if LBS_ENABLE
    static uint32_t s_reqTick = 0;      /* 0 = never queried */
    static int      s_pending = 0;
    static int      s_lastOk = 0;
    static uint32_t s_dayTick = 0;
    static int      s_dayCount = 0;
    static int      s_capLogged = 0;
    HalLbsResult_t res;
    uint32_t now = GetTickNow();
    uint32_t validTick;
    uint32_t lostSec;
    int hasFix, noPos, active;

    if (HAL_LBS_GetResult(&res)) {
        s_pending = 0;
        s_lastOk = 0;
        if (res.ok && PosIsSane(res.lat, res.lon) && res.accM <= LBS_MAX_ACC_M) {
            int used = 0;
            HAL_OS_MutexLock(s_gpsDataMutex);
            /* If fix returns while waiting for the result, drop it (compare with the query time) */
            if (s_validFixTick == 0 || !TickAfter(s_validFixTick, s_reqTick)) {
                s_lbsLat = res.lat;
                s_lbsLon = res.lon;
                s_lbsAccM = res.accM;
                s_lbsTick = (now != 0) ? now : 1;
                used = 1;
            }
            HAL_OS_MutexUnlock(s_gpsDataMutex);
            HAL_LOG("[GNSS/LBS] %s lat=%.6f lon=%.6f acc=%dm",
                    used ? "use" : "fix back meanwhile, drop", res.lat, res.lon, res.accM);
            s_lastOk = 1; /* query succeeded: back off by LBS_INTERVAL_SEC */
        } else {
            HAL_LOG("[GNSS/LBS] reject: ok=%d ret=%d lat=%.6f lon=%.6f acc=%dm",
                    res.ok, res.errCode, res.lat, res.lon, res.accM);
        }
    }
    if (s_pending) {
        /* LBS task returned no result (should not happen): stop waiting */
        if ((now - s_reqTick) < (uint32_t)(LBS_TIMEOUT_SEC + 30) * HAL_TICKS_PER_SEC) return;
        HAL_LOG("[GNSS/LBS] no result after %ds, give up", LBS_TIMEOUT_SEC + 30);
        s_pending = 0;
    }

    HAL_OS_MutexLock(s_gpsDataMutex);
    hasFix = (s_lastSatellites >= GPS_MIN_SATS_FOR_FIX && s_lastLat != 0.0 && s_lastLon != 0.0 &&
              s_lastFixTick != 0 &&
              (now - s_lastFixTick) <= (uint32_t)GPS_FIX_STALE_SEC * HAL_TICKS_PER_SEC);
    validTick = s_validFixTick;
    noPos = (s_holdLat == 0.0 && s_holdLon == 0.0 && s_lbsTick == 0);
    HAL_OS_MutexUnlock(s_gpsDataMutex);
    /* No fix yet so s_isMovingNow is the state at GPS loss; if the ACC wire is off
     * (trusted under accMode) treat as parked */
    active = (s_accWireOn == 1) || (s_isMovingNow && !WireAccOff());

    if (hasFix || !HAL_GNSS_IsPowered()) return;
    lostSec = (validTick != 0) ? (now - validTick) / HAL_TICKS_PER_SEC : now / HAL_TICKS_PER_SEC;
    if (lostSec < (uint32_t)LBS_NO_FIX_WAIT_SEC) return;
    if (!noPos && !active) return;
    if (s_reqTick != 0 &&
        (now - s_reqTick) < (uint32_t)(s_lastOk ? LBS_INTERVAL_SEC : LBS_RETRY_SEC) * HAL_TICKS_PER_SEC) return;

    if (s_dayTick == 0 || (now - s_dayTick) >= (uint32_t)86400u * HAL_TICKS_PER_SEC) {
        s_dayTick = (now != 0) ? now : 1;
        s_dayCount = 0;
        s_capLogged = 0;
    }
    if (s_dayCount >= LBS_MAX_PER_DAY) {
        if (!s_capLogged) {
            HAL_LOG("[GNSS/LBS] %d requests in 24h, stop until next window", s_dayCount);
            s_capLogged = 1;
        }
        return;
    }

    if (HAL_LBS_Request(LBS_TIMEOUT_SEC) == 0) {
        s_reqTick = (now != 0) ? now : 1;
        s_pending = 1;
        s_dayCount++;
        HAL_LOG("[GNSS/LBS] request #%d: no fix %lus, %s",
                s_dayCount, (unsigned long)lostSec, noPos ? "no position yet" : "moving / ACC on");
    }
#endif
}
