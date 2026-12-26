/**
 * @file app_sim.c
 * @brief Monitor SIM insert / remove without URC (SIM hot swap fallback) -- NASA Tracking
 *
 * Processing flow (SIM_Poll called from SmsReceiverTask):
 * 1. Every SIM_POLL_SEC seconds query SIM status (+CPIN).
 * 2. SIM_ABSENT_CONFIRM consecutive not-ready results -> treat as SIM removed.
 * 3. SIM removed longer than SIM_REDETECT_AFTER_SEC: every SIM_REDETECT_INTERVAL_SEC seconds
 *    radio off / on (CFUN 0 -> 1) so the module re-reads the SIM slot.
 * 4. SIM ready again, or ICCID changed while still ready (SIM swapped between
 *    two polls) -> reconfigure SMS, tell NASA to log in again with the new ICCID.
 *
 * Note: This file does NOT #include simcom_api.h directly.
 */
#include "hal/hal_log.h"
#include "hal/hal_os.h"
#include "hal/hal_net.h"
#include "app_config.h"
#include "app_utils.h"
#include "app_sms.h"
#include "app_nasa.h"
#include "app_sim.h"
#include <string.h>

static uint32_t s_lastPollTick = 0;
static uint32_t s_lastIccidTick = 0;
static uint32_t s_absentSinceTick = 0;
static uint32_t s_lastRedetectTick = 0;
static int      s_ready = -1;      /* -1 = unknown (just booted) */
static int      s_notReadyCount = 0;
static int      s_lockedLogged = 0;
static int      s_radioOnPending = 0; /* CFUN=1 after CFUN=0 failed: radio + VSIM still off */
static char     s_iccid[32] = {0};

int SIM_IsReady(void)
{
    return (s_ready == 1) ? 1 : 0;
}

static uint32_t ElapsedSec(uint32_t sinceTick, uint32_t nowTick)
{
    return (nowTick - sinceTick) / HAL_TICKS_PER_SEC;
}

/** SIM just became ready (first time / reinserted) or just swapped: update ICCID, SMS, NASA */
static void OnSimReady(const char *reason)
{
    char iccid[32] = {0};

    if (HAL_NET_GetIccid(iccid, sizeof(iccid)) != 0) {
        /* ICCID not readable yet right after SIM ready: retry on the next poll */
        HAL_LOG("[SIM] %s: ready but ICCID not readable yet", reason);
        return;
    }

    HAL_LOG("[SIM] %s: ready ICCID=%s (old=%s)", reason, iccid, s_iccid[0] ? s_iccid : "-");
    s_ready = 1;
    s_notReadyCount = 0;
    s_absentSinceTick = 0;
    s_lockedLogged = 0;

    if (strcmp(iccid, s_iccid) != 0) {
        strncpy(s_iccid, iccid, sizeof(s_iccid) - 1);
        s_iccid[sizeof(s_iccid) - 1] = '\0';
        NASA_OnSimChanged(s_iccid);
    }

    /* New / reinserted SIM: CNMI must be reconfigured before SMS can be received */
    if (SMS_EnsureReady() != 0) {
        HAL_LOG("[SIM] SMS re-config fail (will work once modem ready)");
    }
}

/**
 * Turn radio back on (CFUN=1), retry up to SIM_RADIO_ON_RETRY times 1 s apart.
 * CFUN=0 also powers off VSIM: if CFUN=1 fails and is not retried, the module stays
 * at CFUN=0 (VSIM = 0 V, no radio) for the whole SIM_REDETECT_INTERVAL_SEC.
 * @return 0 if radio was turned on
 */
static int RadioOnRetry(void)
{
    int i;

    for (i = 1; i <= SIM_RADIO_ON_RETRY; i++) {
        if (HAL_NET_SetRadio(1) == 0) {
            if (i > 1 || s_radioOnPending) HAL_LOG("[SIM] CFUN=1 OK (try %d)", i);
            s_radioOnPending = 0;
            return 0;
        }
        HAL_LOG("[SIM] CFUN=1 fail (try %d/%d)", i, SIM_RADIO_ON_RETRY);
        if (i < SIM_RADIO_ON_RETRY) HAL_OS_TaskSleep(HAL_TICKS_PER_SEC);
    }
    s_radioOnPending = 1;
    return -1;
}

static void RedetectSim(void)
{
    HAL_LOG("[SIM] absent %lus -> radio off/on (CFUN 0/1) to re-detect SIM",
            (unsigned long)ElapsedSec(s_absentSinceTick, GetTickNow()));
    if (HAL_NET_SetRadio(0) != 0) HAL_LOG("[SIM] CFUN=0 fail");
    HAL_OS_TaskSleep(SIM_RADIO_OFF_SEC * HAL_TICKS_PER_SEC);
    if (RadioOnRetry() != 0) {
        HAL_LOG("[SIM] radio still off (CFUN=0) -> retry CFUN=1 every %ds", SIM_POLL_SEC);
    }
}

void SIM_Poll(void)
{
    uint32_t now = GetTickNow();
    int st;

    if (s_lastPollTick != 0 && ElapsedSec(s_lastPollTick, now) < SIM_POLL_SEC) return;
    s_lastPollTick = (now != 0) ? now : 1;

    /* Previous radio-on failed: prioritize turning it back on (VSIM is off, SIM query is useless) */
    if (s_radioOnPending) {
        if (RadioOnRetry() == 0) {
            s_lastRedetectTick = GetTickNow(); /* SIM just powered again: wait a full period */
            s_lastPollTick = s_lastRedetectTick;
        }
        return;
    }

    st = HAL_NET_GetSimState();

    if (st == HAL_SIM_READY) {
        if (s_ready != 1) {
            OnSimReady((s_ready == -1) ? "boot" : "inserted");
            s_lastIccidTick = now;
        } else if (ElapsedSec(s_lastIccidTick, now) >= SIM_ICCID_CHECK_SEC) {
            /* Fast SIM swap between two polls: state still READY but ICCID differs */
            char iccid[32] = {0};
            s_lastIccidTick = now;
            if (HAL_NET_GetIccid(iccid, sizeof(iccid)) == 0 && strcmp(iccid, s_iccid) != 0) {
                OnSimReady("swapped");
            }
        }
        return;
    }

    if (st == HAL_SIM_LOCKED) {
        /* PIN / PUK required: radio off/on will not help */
        if (!s_lockedLogged) {
            HAL_LOG("[SIM] SIM locked (PIN/PUK required)");
            s_lockedLogged = 1;
        }
        s_ready = 0;
        return;
    }

    /* No SIM / SIM error / no reply yet */
    if (s_notReadyCount < SIM_ABSENT_CONFIRM) s_notReadyCount++;
    if (s_notReadyCount < SIM_ABSENT_CONFIRM) return;

    if (s_ready != 0) {
        HAL_LOG("[SIM] not ready (state=%d) -> treat as removed", st);
        s_ready = 0;
        s_absentSinceTick = (now != 0) ? now : 1;
        s_lastRedetectTick = 0;
    }
    if (s_absentSinceTick == 0) s_absentSinceTick = (now != 0) ? now : 1;

    if (ElapsedSec(s_absentSinceTick, now) >= SIM_REDETECT_AFTER_SEC &&
        (s_lastRedetectTick == 0 ||
         ElapsedSec(s_lastRedetectTick, now) >= SIM_REDETECT_INTERVAL_SEC)) {
        RedetectSim();
        s_lastRedetectTick = GetTickNow();
        /* Give the module time to restart the SIM before the next poll */
        s_lastPollTick = s_lastRedetectTick;
    }
}
