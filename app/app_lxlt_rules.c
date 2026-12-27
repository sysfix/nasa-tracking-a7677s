/**
 * @file app_lxlt_rules.c
 * @brief LXLT (continuous driving time) / work-session rule logic (message !NASA,5) -- Pure C Implementation
 */
#include "app_lxlt_rules.h"
#include "app_utils.h"
#include <stdio.h>
#include <string.h>

void LxltRules_Init(LxltState_t *state)
{
    if (!state) return;
    memset(state, 0, sizeof(*state));
}
// Reset km and time counters
void LxltRules_ResetDailyCount(LxltState_t *state, double oldTotalKm)
{
    if (!state) return;
    state->driveMinToday       = 0;
    state->driveAccumSecToday  = 0;
    state->lxltOver4hCount     = 0;
    /* Daily km returns to 0 at the same time: shift the session start mark by the old daily km so the
     * session distance (daily km - mark) keeps the portion already driven before midnight. Previously the
     * mark was set to 0 so a session crossing midnight was recounted from 0 */
    if (oldTotalKm > 0.0) state->workOdomStartKm -= oldTotalKm;
}
// Count km and time
int LxltRules_WorkLxltMinutes(const LxltState_t *state, uint32_t nowTick, uint32_t ticksPerSec)
{
    uint32_t endTick;

    if (!state || state->workLoginTick == 0) return 0;
    if (ticksPerSec == 0) ticksPerSec = 1;
    /* Session just ended: count up to the end so message 5-3 reports the correct minutes */
    endTick = state->workActive ? nowTick : state->workEndTick;
    if (endTick < state->workLoginTick) return 0;
    return (int)((endTick - state->workLoginTick) / (ticksPerSec * 60u));
}
// Count km
int LxltRules_WorkLxltDistMeters(const LxltState_t *state, double currentTotalKm)
{
    double deltaKm;
    if (!state) return 0;
    deltaKm = currentTotalKm - state->workOdomStartKm;
    if (deltaKm < 0.0) deltaKm = 0.0;
    return (int)(deltaKm * 1000.0 + 0.5);
}

// Count time
void LxltRules_WorkAccumDriveTime(LxltState_t *state, uint32_t nowTick, uint32_t ticksPerSec)
{
    uint32_t elapsedSec;
    if (!state) return;
    if (ticksPerSec == 0) ticksPerSec = 1;

    if (!state->workActive) {
        state->workLastAccumTick = nowTick;
        return;
    }
    if (state->workLastAccumTick == 0) {
        state->workLastAccumTick = nowTick;
        return;
    }
    if (nowTick <= state->workLastAccumTick) return;
    elapsedSec = (nowTick - state->workLastAccumTick) / ticksPerSec;
    if (elapsedSec == 0) return;
    state->workLastAccumTick = nowTick;
    state->driveAccumSecToday += elapsedSec;
    state->driveMinToday = (int)(state->driveAccumSecToday / 60u);
}

// Start work session
void LxltRules_StartSession(LxltState_t *state, const char *dateTime, double lat, double lon,
                             double totalKm, uint32_t nowTick, int continuous, LxltEvent_t *outEvent)
{
    if (!state) return;

    if (!continuous) {
        if (dateTime) {
            strncpy(state->workLoginDT, dateTime, sizeof(state->workLoginDT) - 1);
            state->workLoginDT[sizeof(state->workLoginDT) - 1] = '\0';
        }
        state->workLoginLat    = lat;
        state->workLoginLon    = lon;
        state->workLoginTick   = nowTick;
        state->workOdomStartKm = totalKm;
        state->lxltCounted4h   = 0;
    }
    state->workEndTick       = 0;
    state->workActive        = 1;
    state->workStopPending   = 0;
    state->workLastReportTick = nowTick;
    state->workLastAccumTick  = nowTick;

    if (outEvent) {
        memset(outEvent, 0, sizeof(*outEvent));
        outEvent->type = LXLT_EVENT_SEND_TYPE1;
        outEvent->lat  = lat;
        outEvent->lon  = lon;
        if (dateTime) strncpy(outEvent->dateTime, dateTime, sizeof(outEvent->dateTime) - 1);
    }
}
// End work session
void LxltRules_EndSession(LxltState_t *state, const char *dateTime, double lat, double lon,
                           uint32_t nowTick, uint32_t ticksPerSec, LxltEvent_t *outEvent)
{
    uint32_t endTick = nowTick;

    if (!state || !state->workActive) return;
    if (ticksPerSec == 0) ticksPerSec = 1;

    LxltRules_WorkAccumDriveTime(state, nowTick, ticksPerSec);

    if (outEvent) {
        memset(outEvent, 0, sizeof(*outEvent));
        outEvent->type = LXLT_EVENT_SEND_TYPE3;
        outEvent->lat  = lat;
        outEvent->lon  = lon;
        if (dateTime) strncpy(outEvent->dateTime, dateTime, sizeof(outEvent->dateTime) - 1);
    }

    /* Waiting to confirm a stop: the session ends at the moment the vehicle started stopping; the wait
     * time is not counted as driving time */
    if (state->workStopPending && state->workStopStartTick != 0 &&
        nowTick >= state->workStopStartTick) {
        uint32_t waitSec = (nowTick - state->workStopStartTick) / ticksPerSec;

        endTick = state->workStopStartTick;
        state->driveAccumSecToday = (state->driveAccumSecToday > waitSec)
                                  ? (state->driveAccumSecToday - waitSec) : 0;
        state->driveMinToday = (int)(state->driveAccumSecToday / 60u);
        if (outEvent && state->workStopDT[0] != '\0') {
            strncpy(outEvent->endDateTime, state->workStopDT, sizeof(outEvent->endDateTime) - 1);
            outEvent->lat = state->workStopLat;
            outEvent->lon = state->workStopLon;
        }
    }

    state->workActive      = 0;
    state->workStopPending = 0;
    state->workEndTick     = endTick;
    state->lxltCounted4h   = 0;
}
// LXLT (continuous driving time) / work-session rules
int LxltRules_Process(LxltState_t *state, const GpsSnapshot_t *gps,
                      int isMoving, uint32_t nowTick, uint32_t ticksPerSec,
                      const char *dateTime, LxltEvent_t *outEvent)
{
    int lxltMin;
    double lat = (gps != NULL) ? gps->lat : 0.0;
    double lon = (gps != NULL) ? gps->lon : 0.0;
    double totalKm = (gps != NULL) ? gps->totalKm : 0.0;

    if (!state || !outEvent) return 0;
    memset(outEvent, 0, sizeof(*outEvent));
    if (ticksPerSec == 0) ticksPerSec = 1;

    LxltRules_WorkAccumDriveTime(state, nowTick, ticksPerSec);

    if (state->workActive) {
        lxltMin = LxltRules_WorkLxltMinutes(state, nowTick, ticksPerSec);
        if (lxltMin >= WORK_LXLT_LIMIT_MIN && !state->lxltCounted4h) {
            state->lxltOver4hCount++;
            state->lxltCounted4h = 1;
        }

        if (!isMoving) {
            if (!state->workStopPending) {
                state->workStopPending = 1;
                state->workStopStartTick = nowTick;
                state->workStopLat = lat;
                state->workStopLon = lon;
                state->workStopDT[0] = '\0';
                if (dateTime) {
                    strncpy(state->workStopDT, dateTime, sizeof(state->workStopDT) - 1);
                    state->workStopDT[sizeof(state->workStopDT) - 1] = '\0';
                }
            } else if ((nowTick - state->workStopStartTick) >=
                       (uint32_t)WORK_LOGOUT_STOP_SEC * ticksPerSec) {
                LxltRules_EndSession(state, dateTime, lat, lon, nowTick, ticksPerSec, outEvent);
                return 1;
            }
        } else {
            /* Moving: reset the pending flag */
            state->workStopPending = 0;
        }

        /* Send periodic 5-2 every 60s */
        if (state->workActive && (nowTick - state->workLastReportTick) >=
            (uint32_t)WORK_PERIODIC_SEC * ticksPerSec) {
            state->workLastReportTick = nowTick;
            outEvent->type = LXLT_EVENT_SEND_TYPE2;
            outEvent->lat  = lat;
            outEvent->lon  = lon;
            if (dateTime) strncpy(outEvent->dateTime, dateTime, sizeof(outEvent->dateTime) - 1);
            return 1;
        }
    } else {
        /* Stopped -> moving edge: start a new trip (5-1) */
        if (isMoving && !state->workWasMoving) {
            LxltRules_StartSession(state, dateTime, lat, lon, totalKm, nowTick, 0, outEvent);
            state->workWasMoving = isMoving;
            return 1;
        }
    }

    state->workWasMoving = isMoving;
    return 0;
}

// Checksum and end
static void AppendChecksumAndEndLocal(char *out, size_t size, const char *payload)
{
    uint32_t checksum = Buffer_GetChecksum((const uint8_t *)payload, (uint32_t)strlen(payload));
    (void)snprintf(out, size, "%s*%lu\r", payload, (unsigned long)checksum);
}
// Build work-session data string
void BuildWorkFramePayload(char *out, size_t size, const char *msgId,
                            const char *dateTime, int msgType,
                            const char *driverName, const char *driverLicense,
                            const LxltState_t *state, uint32_t nowTick, uint32_t ticksPerSec,
                            double currentTotalKm, const char *logoutDT,
                            double logoutLat, double logoutLon)
{
    static char payload[420];
    int lxltMin = LxltRules_WorkLxltMinutes(state, nowTick, ticksPerSec);
    int distM   = LxltRules_WorkLxltDistMeters(state, currentTotalKm);
    const char *dName = (driverName != NULL) ? driverName : "";
    const char *dLic  = (driverLicense != NULL) ? driverLicense : "";
    const char *wLoginDT = (state != NULL) ? state->workLoginDT : "";
    double wLoginLat = (state != NULL) ? state->workLoginLat : 0.0;
    double wLoginLon = (state != NULL) ? state->workLoginLon : 0.0;
    int over4h = (state != NULL) ? state->lxltOver4hCount : 0;
    int driveMin = (state != NULL) ? state->driveMinToday : 0;

    payload[0] = '\0';
    if (msgType == 1) {
        (void)snprintf(payload, sizeof(payload),
                       "!NASA,5,%s,%s,%d,%s,%s,%s,%.6f,%.6f,%d,%d,,,%d,%d,",
                       msgId, dateTime, msgType,
                       dName, dLic,
                       wLoginDT, wLoginLat, wLoginLon,
                       lxltMin, driveMin, over4h, distM);
    } else {
        const char *outDt = (logoutDT != NULL) ? logoutDT : dateTime;
        (void)snprintf(payload, sizeof(payload),
                       "!NASA,5,%s,%s,%d,%s,%s,%s,%.6f,%.6f,%d,%d,%s,%.6f,%.6f,%d,%d,",
                       msgId, dateTime, msgType,
                       dName, dLic,
                       wLoginDT, wLoginLat, wLoginLon,
                       lxltMin, driveMin,
                       outDt, logoutLat, logoutLon,
                       over4h, distM);
    }
    AppendChecksumAndEndLocal(out, size, payload);
}
