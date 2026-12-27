/**
 * @file app_fota.c
 * @brief REMOTE FIRMWARE UPDATE (FOTA) -- NASA Tracking
 *
 * Processing flow:
 * 1. Command "na,33,<URL>" (SMS / Server) calls FOTA_Request() -- returns immediately.
 * 2. The FOTA task selects the update type from the filename in the URL:
 *    - customer_app.bin → APPLICATION update: download into the update partition
 *      (HTTP/HTTPS/FTP), verify CRC. Pass → reset, bootloader loads the new application.
 *    - any other name (e.g. system_patch.bin) → SYSTEM update: SDK downloads the delta
 *      package (adiff), reports progress via callback. Reaches 100% → reset to apply.
 *    Retry up to FOTA_MAX_ATTEMPTS times.
 * 3. Error → keep the running firmware, report the error.
 *
 * During download, the nasa_reporter task still runs normally (still feeds the watchdog).
 *
 * Note: This file does NOT #include simcom_api.h directly.
 * All hardware interaction goes through the HAL layer.
 */
#include "hal/hal_log.h"
#include "hal/hal_os.h"
#include "hal/hal_sms.h"
#include "hal/hal_fota.h"
#include "app_config.h"
#include "app_fota.h"
#include "app_nasa.h"
#include <stdio.h>
#include <string.h>

typedef enum {
    FOTA_STATE_IDLE = 0,
    FOTA_STATE_PENDING,
    FOTA_STATE_DOWNLOADING,
    FOTA_STATE_REBOOTING
} FotaState_t;

static volatile FotaState_t s_state = FOTA_STATE_IDLE;
static char s_url[FOTA_URL_MAX_LEN];
static char s_notifyPhone[20];

/* Result waiting to be sent to the Server (when the command came from the Server). The FOTA task only writes
 * here; the NASA task takes it and sends over the socket so two tasks do not write the socket. */
static volatile int s_notifyServer = 0;
static volatile int s_serverMsgReady = 0;
static char s_serverMsg[64];

/* System FOTA status updated by the SDK callback */
static volatile int      s_sysStatus = 0;
static volatile uint32_t s_sysCbCount = 0;

static HalTaskRef_t s_fotaTaskRef = NULL;
static uint8_t      s_fotaTaskStack[1024 * 10];

/** Report the result to the command source: SMS (command from SMS) or Server (command from Server) */
static void Notify(const char *msg)
{
    HAL_LOG("[FOTA] %s", msg);
    if (s_notifyServer) {
        strncpy(s_serverMsg, msg, sizeof(s_serverMsg) - 1);
        s_serverMsg[sizeof(s_serverMsg) - 1] = '\0';
        s_serverMsgReady = 1;
    }
    if (s_notifyPhone[0]) {
        HAL_SMS_Send(s_notifyPhone, msg);
    }
}

/** @return 1 if the URL points to an application package (customer_app.bin), 0 if it is a system package */
static int IsAppPackageUrl(const char *url)
{
    size_t ulen = strlen(url);
    size_t nlen = strlen(FOTA_APP_FILE_NAME);

    return (ulen > nlen && url[ulen - nlen - 1] == '/' &&
            strcmp(url + ulen - nlen, FOTA_APP_FILE_NAME) == 0) ? 1 : 0;
}

/** Download customer_app.bin + verify CRC. @return 0 if the package is ready to apply */
static int DoAppUpdate(uint32_t *size)
{
    int attempt;
    int ret = -1;

    for (attempt = 1; attempt <= FOTA_MAX_ATTEMPTS; attempt++) {
        HAL_LOG("[FOTA] download %d/%d: %s", attempt, FOTA_MAX_ATTEMPTS, s_url);
        ret = HAL_FOTA_AppDownload(s_url, FOTA_RECV_TIMEOUT_MS);
        if (ret != 0) {
            HAL_LOG("[FOTA] download fail ret=%d", ret);
        } else {
            ret = HAL_FOTA_AppPackageVerify(size);
            if (ret == 0) break;
            HAL_LOG("[FOTA] package CRC fail ret=%d size=%u", ret, (unsigned)*size);
            ret = FOTA_ERR_CRC;
        }
        if (attempt < FOTA_MAX_ATTEMPTS) {
            HAL_OS_TaskSleep(FOTA_RETRY_DELAY_SEC * HAL_TICKS_PER_SEC);
        }
    }
    return ret;
}

/* Callback runs in the SDK task: only record status; processing is in sTask_Fota */
static int SysFotaCb(int status)
{
    s_sysStatus = status;
    s_sysCbCount++;
    return 0;
}

/** Download the system delta package (system_patch.bin). @return 0 if download + verify finished */
static int DoSysUpdate(void)
{
    int attempt;
    int ret = -1;

    for (attempt = 1; attempt <= FOTA_MAX_ATTEMPTS; attempt++) {
        uint32_t lastCount = 0;
        int lastPct = -1;
        int idleSec = 0;

        s_sysStatus = 0;
        s_sysCbCount = 0;
        HAL_LOG("[FOTA] system download %d/%d: %s", attempt, FOTA_MAX_ATTEMPTS, s_url);
        ret = HAL_FOTA_SysStart(s_url, SysFotaCb);
        if (ret != 0) {
            HAL_LOG("[FOTA] system start fail ret=%d", ret);
        } else {
            for (;;) {
                int st;

                HAL_OS_TaskSleep(HAL_TICKS_PER_SEC);
                st = s_sysStatus;
                if (s_sysCbCount != lastCount) {
                    lastCount = s_sysCbCount;
                    idleSec = 0;
                    if (st == 100) return 0;
                    if (st < 0 || st > 100) {
                        HAL_LOG("[FOTA] system download fail status=%d", st);
                        ret = FOTA_ERR_SYS_FAIL;
                        break;
                    }
                    if (st != lastPct) {
                        lastPct = st;
                        HAL_LOG("[FOTA] system download %d%%", st);
                    }
                } else if (++idleSec >= FOTA_SYS_STALL_SEC) {
                    /* The SDK session may still be hung → do not start an overlapping retry */
                    HAL_LOG("[FOTA] system download stalled (last status=%d)", st);
                    return FOTA_ERR_SYS_TIMEOUT;
                }
            }
        }
        if (attempt < FOTA_MAX_ATTEMPTS) {
            HAL_OS_TaskSleep(FOTA_RETRY_DELAY_SEC * HAL_TICKS_PER_SEC);
        }
    }
    return ret;
}

static void sTask_Fota(void *argv)
{
    char msg[64];
    (void)argv;

    for (;;) {
        int ret;
        int isApp;
        uint32_t size = 0;

        if (s_state != FOTA_STATE_PENDING) {
            HAL_OS_TaskSleep(HAL_TICKS_PER_SEC);
            continue;
        }
        s_state = FOTA_STATE_DOWNLOADING;

        /* Wait until the command-receive task has sent the "dang update firmware" reply (over
         * Server socket or SMS) before letting the SDK touch PDP/flash. */
        HAL_OS_TaskSleep(FOTA_START_DELAY_SEC * HAL_TICKS_PER_SEC);

        isApp = IsAppPackageUrl(s_url);
        ret = isApp ? DoAppUpdate(&size) : DoSysUpdate();

        if (ret != 0) {
            snprintf(msg, sizeof(msg), "update firmware loi: %d", ret);
            Notify(msg);
            s_state = FOTA_STATE_IDLE;
            continue;
        }

        s_state = FOTA_STATE_REBOOTING;
        if (isApp) {
            snprintf(msg, sizeof(msg), "update firmware ok (%u byte), khoi dong lai",
                     (unsigned)size);
        } else {
            snprintf(msg, sizeof(msg), "tai firmware he thong ok, khoi dong lai de nap");
        }
        Notify(msg);
        HAL_OS_TaskSleep(HAL_TICKS_PER_SEC * 5);
        NASA_SysReset(RST_CAUSE_FOTA);
    }
}

int FOTA_IsBusy(void)
{
    return (s_state != FOTA_STATE_IDLE) ? 1 : 0;
}

int FOTA_TakeServerResult(char *out, int outsz)
{
    if (!s_serverMsgReady || !out || outsz <= 0) return 0;
    strncpy(out, s_serverMsg, (size_t)outsz - 1);
    out[outsz - 1] = '\0';
    s_serverMsgReady = 0;
    return 1;
}

int FOTA_Request(const char *url, const char *notifyPhone, int notifyServer)
{
    const char *p;
    const char *prefix = "";

    if (!url) return FOTA_REQ_BAD_URL;
    while (*url == ' ' || *url == '\t') url++;
    if (url[0] == '\0') return FOTA_REQ_BAD_URL;
    for (p = url; *p; p++) {
        if (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') return FOTA_REQ_BAD_URL;
    }

    if (strstr(url, "://") == NULL) {
        prefix = "http://";
    } else if (strncmp(url, "http://", 7) != 0 && strncmp(url, "https://", 8) != 0 &&
               strncmp(url, "ftp://", 6) != 0 && strncmp(url, "ftps://", 7) != 0) {
        return FOTA_REQ_BAD_URL;
    }
    if (strlen(prefix) + strlen(url) >= sizeof(s_url)) return FOTA_REQ_BAD_URL;

    if (s_state != FOTA_STATE_IDLE) return FOTA_REQ_BUSY;

    if (s_fotaTaskRef == NULL) {
        if (HAL_OS_TaskCreate(&s_fotaTaskRef, s_fotaTaskStack, sizeof(s_fotaTaskStack),
                              20, "fota_task", sTask_Fota, NULL) != 0) {
            s_fotaTaskRef = NULL;
            HAL_LOG("[FOTA] create task fail");
            return FOTA_REQ_NO_TASK;
        }
    }

    snprintf(s_url, sizeof(s_url), "%s%s", prefix, url);
    s_notifyServer = notifyServer ? 1 : 0;
    s_serverMsgReady = 0;
    s_notifyPhone[0] = '\0';
    if (notifyPhone && notifyPhone[0]) {
        strncpy(s_notifyPhone, notifyPhone, sizeof(s_notifyPhone) - 1);
        s_notifyPhone[sizeof(s_notifyPhone) - 1] = '\0';
    }
    s_state = FOTA_STATE_PENDING;
    return FOTA_REQ_OK;
}
