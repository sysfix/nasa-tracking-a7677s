/**
 * @file app_lxlt_rules.h
 * @brief LXLT (continuous driving) / work-session rules module (!NASA,5 frames) -- Pure C Logic
 */
#ifndef APP_LXLT_RULES_H
#define APP_LXLT_RULES_H

#include <stdint.h>
#include <stddef.h>
#include "app_gps.h"

#define WORK_LXLT_LIMIT_MIN      240 /* 4 hours = 240 minutes */
#define WORK_LOGOUT_STOP_SEC     900 /* Stopped 15 minutes then auto logout */
#define WORK_PERIODIC_SEC        60  /* Report 5-2 every 60 seconds while in a session */

typedef enum {
    LXLT_EVENT_NONE = 0,
    LXLT_EVENT_SEND_TYPE1 = 1, /* Work session started (5-1) */
    LXLT_EVENT_SEND_TYPE2 = 2, /* Periodic work-session report (5-2) */
    LXLT_EVENT_SEND_TYPE3 = 3  /* Work session ended (5-3) */
} LxltEventType_t;

typedef struct {
    LxltEventType_t type;
    char            dateTime[40];
    double          lat;
    double          lon;
    char            endDateTime[40]; /* 5-3: time the vehicle started stopping ("" = use dateTime) */
} LxltEvent_t;

typedef struct {
    int      workActive;
    char     workLoginDT[40];
    double   workLoginLat;
    double   workLoginLon;
    uint32_t workLoginTick;
    uint32_t workLastReportTick;
    int      workStopPending;
    uint32_t workStopStartTick;
    int      workWasMoving;
    int      driveMinToday;       /* Accumulated driving minutes today (LXTN) */
    uint32_t driveAccumSecToday;
    int      lxltOver4hCount;    /* Number of LXLT (continuous driving) violations over 4 h today */
    int      lxltCounted4h;
    double   workOdomStartKm;
    uint32_t workLastAccumTick;
    uint32_t workEndTick;        /* tick when the just-closed session ended (so 5-3 reports the correct minutes) */
    char     workStopDT[40];     /* time / position when the vehicle started stopping */
    double   workStopLat;
    double   workStopLon;
} LxltState_t;

void LxltRules_Init(LxltState_t *state);
/** New calendar day; oldTotalKm = daily km immediately before reset to 0 */
void LxltRules_ResetDailyCount(LxltState_t *state, double oldTotalKm);

int  LxltRules_WorkLxltMinutes(const LxltState_t *state, uint32_t nowTick, uint32_t ticksPerSec);
int  LxltRules_WorkLxltDistMeters(const LxltState_t *state, double currentTotalKm);
void LxltRules_WorkAccumDriveTime(LxltState_t *state, uint32_t nowTick, uint32_t ticksPerSec);

void LxltRules_StartSession(LxltState_t *state, const char *dateTime, double lat, double lon,
                             double totalKm, uint32_t nowTick, int continuous, LxltEvent_t *outEvent);

void LxltRules_EndSession(LxltState_t *state, const char *dateTime, double lat, double lon,
                           uint32_t nowTick, uint32_t ticksPerSec, LxltEvent_t *outEvent);

/**
 * @brief Process work-session rules and check LXLT (continuous driving) > 4 h violations
 * @return 1 if an LXLT event occurred (outEvent), 0 otherwise
 */
int LxltRules_Process(LxltState_t *state, const GpsSnapshot_t *gps,
                      int isMoving, uint32_t nowTick, uint32_t ticksPerSec,
                      const char *dateTime, LxltEvent_t *outEvent);

void BuildWorkFramePayload(char *out, size_t size, const char *msgId,
                            const char *dateTime, int msgType,
                            const char *driverName, const char *driverLicense,
                            const LxltState_t *state, uint32_t nowTick, uint32_t ticksPerSec,
                            double currentTotalKm, const char *logoutDT,
                            double logoutLat, double logoutLon);

#endif /* APP_LXLT_RULES_H */
