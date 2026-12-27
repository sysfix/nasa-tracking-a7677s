/**
 * @file app_cmd.c
 * @brief COMMAND PARSER AND EXECUTOR (AT / SMS / SERVER COMMAND PARSER)
 *
 * This file is responsible for:
 * 1. Parsing commands of the form "na,code,param..." (set commands - SET)
 *    and "sa,code" (query commands - GET) received from SMS or Server.
 * 2. Returning command results packed in the !NASA,13,... protocol to the Server
 *    or as an SMS reply.
 * 3. Checking authorization (Phone 1, Phone 2, config lock).
 *
 * Note: This file does NOT #include simcom_api.h directly.
 * All hardware interaction goes through the HAL layer.
 */
#include "hal/hal_log.h"
#include "hal/hal_os.h"
#include "hal/hal_gpio.h"
#include "hal/hal_net.h"
#include "hal/hal_gnss.h"
#include "hal/hal_sms.h"
#include "app_config.h"
#include "app_cfg.h"
#include "app_cmd.h"
#include "app_gps.h"
#include "app_network.h"
#include "app_backup.h"
#include "drv_en25qh64a.h"
#include "drv_lis3dsh.h"
#include "app_sim.h"
#include "app_utils.h"
#include "app_nasa.h"
#include "app_fota.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

char *strtok_r(char *str, const char *delim, char **saveptr);

/**
 * Start FOTA from the remainder of the command (URL may contain commas).
 * @return 1 if the request was accepted; 0 if rejected (reason written to resp)
 */
static int StartFota(const char *url, const char *src, const char *fromPhone,
                     char *resp, int respsz)
{
    int ret = FOTA_Request(url, fromPhone, (src && strcmp(src, "SERVER") == 0) ? 1 : 0);

    HAL_LOG("[FOTA] Update requested via URL: %s ret=%d", url ? url : "", ret);
    if (ret == FOTA_REQ_OK) return 1;
    snprintf(resp, respsz, "%s",
             (ret == FOTA_REQ_BUSY)    ? "dang update firmware, vui long cho" :
             (ret == FOTA_REQ_BAD_URL) ? "ERROR url khong hop le" : "ERROR");
    return 0;
}

/* Mutex protecting the command-reply path */
static HalMutexRef_t s_cmdReplyMutex = NULL;

/**
 * @brief Reply with command result to the requesting source channel (SMS or Server TCP)
 * @param reply Function pointer that sends the reply
 * @param ctx Send context (e.g. SMS sender phone or Server socket)
 * @param src Command source ("SERVER", "SMS", ...)
 * @param msg Reply content
 */
static void Reply(CmdReplyFn reply, void *ctx, const char *src, const char *msg)
{
    /* Local stack arrays keep this thread-safe */
    char payload[384];
    char out[420];
    uint32_t cs;
    const char *content;
    const char *stripped;
    char dateTime[40] = {0};
    uint32_t msgId;

    if (!reply || !msg || !msg[0]) return;

    if (s_cmdReplyMutex == NULL) {
        HAL_OS_MutexCreate(&s_cmdReplyMutex);
    }
    HAL_OS_MutexLock(s_cmdReplyMutex);

    /* SMS / Local: send the text as-is to the user */
    if (!src || strcmp(src, "SERVER") != 0) {
        reply(msg, ctx);
        HAL_OS_MutexUnlock(s_cmdReplyMutex);
        return;
    }

    /* If msg is already packed as !NASA,...*checksum, send it as-is */
    if (strncmp(msg, "!NASA", 5) == 0 && strchr(msg, '*') != NULL) {
        reply(msg, ctx);
        HAL_OS_MutexUnlock(s_cmdReplyMutex);
        return;
    }

    content = msg;
    if (strncmp(msg, "!NASA,13,", 9) == 0)
        content = msg + 9;

    /* Strip the "sa,X " prefix (if present) when sending the reply to the Server */
    stripped = content;
    if (strncmp(content, "sa,", 3) == 0) {
        const char *p = content + 3;
        while (*p >= '0' && *p <= '9') {
            p++;
        }
        if (*p == ' ') {
            stripped = p + 1;
        } else {
            stripped = p;
        }
    }

    BuildDateTimeAutoFallback(dateTime, sizeof(dateTime));
    msgId = NASA_GetNextMessageId();

    /* Pack the Server command reply in the standard form: !NASA,13,<msgId>,<dateTime>,<stripped>,*checksum */
    snprintf(payload, sizeof(payload), "!NASA,13,%lu,%s,%s,", (unsigned long)msgId, dateTime, stripped);
    cs = Buffer_GetChecksum((const uint8_t *)payload, (uint32_t)strlen(payload));
    snprintf(out, sizeof(out), "%s*%lu", payload, (unsigned long)cs);
    reply(out, ctx);

    HAL_OS_MutexUnlock(s_cmdReplyMutex);
}

void CMD_ReplyServer(const char *msg, CmdReplyFn reply, void *ctx)
{
    Reply(reply, ctx, "SERVER", msg);
}

/** Reject execution when the phone has no permission or the device config is locked */
static void Deny(CmdReplyFn reply, void *ctx, const char *src)
{
    Reply(reply, ctx, src, "Ban khong co quyen thuc hien chuc nang nay");
}

/** Extract the next parameter from a comma-separated command string */
static int NextToken(char **save, char *out, int outsz)
{
    char *t = strtok_r(NULL, ",", save);
    if (!t) {
        if (out && outsz > 0) out[0] = '\0';
        return 0;
    }
    strncpy(out, t, outsz - 1);
    out[outsz - 1] = '\0';
    return 1;
}

/**
 * @brief MAIN HANDLER - Parse and execute a command from SMS / Server
 * @param body Received command text (e.g. "na,1,103.27.60.10,9999" or "sa,29")
 * @param src Command source ("SMS" or "SERVER")
 * @param fromPhone Phone number that sent the command (if received over SMS)
 * @param reply Result reply function
 * @param ctx Extra argument for the reply function
 */
void CMD_Execute(const char *body, const char *src, const char *fromPhone,
                 CmdReplyFn reply, void *ctx)
{
    char buf[256];
    char *save = NULL;
    char *tag;
    char *codeStr;
    int code;
    int isSet;
    char resp[384];
    char a[96], b[96];

    if (!body || body[0] == '\0') return;

    /* Ignore periodic data-protocol messages !NASA,... (handled in the NASA module) */
    if (strncmp(body, "!NASA", 5) == 0) return;

    strncpy(buf, body, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';

    tag = strtok_r(buf, ",", &save);
    if (!tag) return;

    /* Support the old reset command for compatibility (legacy) */
    if (strcmp(tag, "reset#") == 0 || (strcmp(tag, "reset") == 0)) {
        Reply(reply, ctx, src, "OK");
        HAL_OS_TaskSleep(200);
        NASA_SysReset(RST_CAUSE_CMD_RESET);
        return;
    }

    /* Old FOTA firmware-update command */
    if (strcmp(tag, "update") == 0) {
        if (!CFG_CanChangeProtected(src, fromPhone)) { Deny(reply, ctx, src); return; }
        if (StartFota(save, src, fromPhone, resp, sizeof(resp)))
            snprintf(resp, sizeof(resp), "Update Firmware ok");
        Reply(reply, ctx, src, resp);
        return;
    }

    /* debug,1 / debug,0: enable / disable mirroring logs to the USB virtual COM (not saved,
     * reboot turns it off); "debug" with no argument only reports status */
    if (strcmp(tag, "debug") == 0) {
        if (NextToken(&save, a, sizeof(a))) {
            if (strcmp(a, "1") == 0 || strcmp(a, "0") == 0) {
                if (HAL_LOG_SetUsbMirror(a[0] == '1') != 0) {
                    Reply(reply, ctx, src, "ERROR khong bat duoc log USB");
                    return;
                }
                HAL_LOG("[CMD/%s] debug usb %s", src ? src : "?", a[0] == '1' ? "on" : "off");
            } else {
                Reply(reply, ctx, src, "ERROR debug,1 = bat, debug,0 = tat");
                return;
            }
        }
        snprintf(resp, sizeof(resp), "debug usb: %s%s",
                 HAL_LOG_GetUsbMirror() ? "bat" : "tat",
                 (HAL_LOG_GetUsbMirror() && !HAL_OS_UsbConnected()) ? " (chua cam USB)" : "");
        Reply(reply, ctx, src, resp);
        return;
    }

    /* Accept only prefix "na" (set - SET) or "sa" (query - GET) */
    if (strcmp(tag, "na") != 0 && strcmp(tag, "sa") != 0) {
        HAL_LOG("[CMD/%s] ignore unknown tag: %s", src ? src : "?", tag);
        return;
    }

    /* A command (SMS / Server) wakes from sleep to process and reply */
    NASA_WakeRequest((src && strcmp(src, "SERVER") == 0) ? "server command" :
                     (src && strcmp(src, "COM") == 0)    ? "COM command" : "SMS command");

    isSet = (strcmp(tag, "na") == 0);
    codeStr = strtok_r(NULL, ",", &save);
    if (!codeStr) return;
    code = atoi(codeStr);
    resp[0] = '\0';

    HAL_LOG("[CMD/%s] %s code=%d raw=%s", src ? src : "?", isSet ? "SET" : "GET", code, body);

    /* COMMAND CODE DISPATCHER */
    switch (code) {

    /* --- Code 1: Set / read Server IP & port --- */
    case 1:
        if (isSet) {
            if (!CFG_CanChangeProtected(src, fromPhone)) { Deny(reply, ctx, src); return; }
            if (!NextToken(&save, a, sizeof(a))) { Reply(reply, ctx, src, "ERROR"); return; }
            if (!NextToken(&save, b, sizeof(b))) { Reply(reply, ctx, src, "ERROR"); return; }
            CFG_SetServer(a, atoi(b));
            CFG_Save();
        }
        snprintf(resp, sizeof(resp), "sa,1 ip/port: %s / %d", CFG_GetServerHost(), CFG_GetServerPort());
        break;

    /* --- Code 2: Control D_OUT output (fuel/power cut relay) --- */
    case 2:
    {
        if (isSet) {
            if (!NextToken(&save, a, sizeof(a))) { Reply(reply, ctx, src, "ERROR"); return; }
            int val = 0;
            if (strcmp(a, "on") == 0 || strcmp(a, "1") == 0) {
                val = 1;
            } else if (strcmp(a, "off") == 0 || strcmp(a, "0") == 0) {
                val = 0;
            } else {
                val = atoi(a);
            }
            CFG_SetDout(val);
            CFG_Save();
            HAL_GPIO_Write(GPIO_DOUT, CFG_GetDout() ? 1 : 0);
        }
        snprintf(resp, sizeof(resp), "sa,2 dieu khien ra: %s", CFG_GetDout() ? "bat" : "tat");
        break;
    }

    /* --- Code 4: Set / read report period (moving / stopped) --- */
    case 4:
        if (isSet) {
            if (!NextToken(&save, a, sizeof(a)) || !NextToken(&save, b, sizeof(b))) {
                Reply(reply, ctx, src, "ERROR"); return;
            }
            CFG_SetPeriod(atoi(a), atoi(b));
            CFG_Save();
        }
        snprintf(resp, sizeof(resp), "sa,4 tan suat truyen: %d/%d",
                 CFG_GetPeriodMoving(), CFG_GetPeriodStopped());
        break;

    /* --- Code 3: Set / read GNSS satellite mode --- */
    case 3:
    {
        int applied = 0;
        if (isSet) {
            int m;
            if (!NextToken(&save, a, sizeof(a))) { Reply(reply, ctx, src, "ERROR"); return; }
            m = atoi(a);
            if (m < GNSS_MODE_MIN || m > GNSS_MODE_MAX) { Reply(reply, ctx, src, "ERROR"); return; }
            CFG_SetGnssMode(m);
            CFG_Save();
            applied = (HAL_GNSS_SetMode(m) == 0);
        }
        {
            static const char *const names[] = { "?", "GPS+BDS+QZSS", "BDS", "GPS+QZSS" };
            int m = CFG_GetGnssMode();
            int now = HAL_GNSS_GetMode();
            snprintf(resp, sizeof(resp), "sa,3 che do ve tinh: %d %s (dang chay: %d)%s",
                     m, names[m], now,
                     (isSet && !applied) ? " - chua ap dung, se ap dung sau reset" : "");
        }
        break;
    }

    /* --- Code 8: Set / read ACC detection mode (wire / speed) --- */
    case 8:
        if (isSet) {
            if (!NextToken(&save, a, sizeof(a))) { Reply(reply, ctx, src, "ERROR"); return; }
            CFG_SetAccMode(atoi(a));
            CFG_Save();
        }
        {
            int m = CFG_GetAccMode();
            const char *txt = (m == 0) ? "khong dau day ACC" :
                              (m == 1) ? "co dau day ACC" : "co dau + khong dau ACC";
            snprintf(resp, sizeof(resp), "sa,8 %s", txt);
        }
        break;

    /* --- Code 9: Reset / reboot device --- */
    case 9:
        if (isSet) {
            snprintf(resp, sizeof(resp), "reset ok");
            Reply(reply, ctx, src, resp);
            HAL_OS_TaskSleep(HAL_TICKS_PER_SEC * 5);
            NASA_SysReset(RST_CAUSE_CMD9);
            return;
        }
        break;

    /* --- Code 10: Set / read overspeed warning threshold (km/h) --- */
    case 10:
        if (isSet) {
            if (!NextToken(&save, a, sizeof(a))) { Reply(reply, ctx, src, "ERROR"); return; }
            CFG_SetSpeedThresh(atoi(a));
            CFG_Save();
        }
        snprintf(resp, sizeof(resp), "sa,10 nguong van toc: %d km/h", CFG_GetSpeedThresh());
        break;

    /* --- Code 11: Set / read Silent Mode --- */
    case 11:
        if (isSet) {
            if (!NextToken(&save, a, sizeof(a))) { Reply(reply, ctx, src, "ERROR"); return; }
            CFG_SetSilentMode(atoi(a));
            CFG_Save();
        }
        snprintf(resp, sizeof(resp), "sa,11 trang thai im lang: %s",
                 CFG_GetSilentMode() ? "bat" : "tat");
        break;

    /* --- Code 12: Request replay of old trip data from Flash backup --- */
    case 12:
        if (isSet) {
            if (!NextToken(&save, a, sizeof(a)) || !NextToken(&save, b, sizeof(b))) {
                Reply(reply, ctx, src, "ERROR"); return;
            }
            NASA_RequestReplay(a, b);
            snprintf(resp, sizeof(resp), "bat dau truyen lai du lieu cu");
        }
        break;

    /* --- Code 14: Driver login / logout toggle --- */
    case 14:
        if (isSet) {
            if (CFG_IsDriverLoggedIn()) {
                NASA_DriverLogout();
                snprintf(resp, sizeof(resp), "sa,14 dang xuat lai xe: %s / %s",
                         CFG_GetDriverName(), CFG_GetDriverLicense());
            } else {
                NASA_DriverLogin();
                snprintf(resp, sizeof(resp), "sa,14 dang nhap lai xe: %s / %s",
                         CFG_GetDriverName(), CFG_GetDriverLicense());
            }
        } else {
            snprintf(resp, sizeof(resp), "sa,14 trang thai lai xe: %s / %s / %s",
                     CFG_GetDriverName(), CFG_GetDriverLicense(),
                     CFG_IsDriverLoggedIn() ? "login" : "logout");
        }
        break;

    /* --- Codes 17 & 18: Set / read owner phone numbers (Phone 1 & Phone 2) --- */
    case 17:
    case 18:
    {
        int idx = (code == 17) ? 1 : 2;
        if (isSet) {
            if (!CFG_CanChangeProtected(src, fromPhone)) { Deny(reply, ctx, src); return; }
            if (!NextToken(&save, a, sizeof(a))) { Reply(reply, ctx, src, "ERROR"); return; }
            CFG_SetPhone(idx, a);
            CFG_Save();
        }
        snprintf(resp, sizeof(resp), "sa,%d so dien thoai %d: %s", code, idx, CFG_GetPhone(idx));
        break;
    }

    /* --- Code 25: Set / read driver name & GPLX (driver license number) --- */
    case 25:
        if (isSet) {
            if (!NextToken(&save, a, sizeof(a))) { Reply(reply, ctx, src, "ERROR"); return; }
            if (!NextToken(&save, b, sizeof(b))) { Reply(reply, ctx, src, "ERROR"); return; }
            if (CFG_IsDriverLoggedIn()) {
                int same = (strcmp(a, CFG_GetDriverName()) == 0 &&
                            strcmp(b, CFG_GetDriverLicense()) == 0);
                if (!same) {
                    NASA_DriverLogout();
                    CFG_SetDriver(a, b, 0);
                    NASA_DriverLogin();
                } else {
                    CFG_SetDriver(a, b, 1);
                }
            } else {
                CFG_SetDriver(a, b, 0);
                NASA_DriverLogin();
            }
        }
        snprintf(resp, sizeof(resp), "sa,25 lai xe: %s / %s / %s",
                 CFG_GetDriverName(), CFG_GetDriverLicense(),
                 CFG_IsDriverLoggedIn() ? "login" : "logout");
        break;

    /* --- Code 26: Set / read stop/park confirm time (seconds) --- */
    case 26:
        if (isSet) {
            if (!NextToken(&save, a, sizeof(a))) { Reply(reply, ctx, src, "ERROR"); return; }
            CFG_SetParkConfirmSec(atoi(a));
            CFG_Save();
        }
        snprintf(resp, sizeof(resp), "sa,26 thoi gian ghi nhan dung/do: %d giay",
                 CFG_GetParkConfirmSec());
        break;

    /* --- Code 27: Query current GPS coordinates (returns a Google Maps link) --- */
    case 27:
    {
        GpsSnapshot_t gps = {0};
        GPS_Snapshot(&gps);
        /* Has fix: #OK. GPS lost: last position (#LAST) or cell-tower position
         * (#LBS<accuracy>m). Never had a position: NO FIX */
        if (gps.source != GPS_SRC_NONE) {
            char tag[24];
            int latD = (int)gps.lat;
            double latM = (gps.lat - latD) * 60.0;
            if (latM < 0) latM = -latM;
            int lonD = (int)gps.lon;
            double lonM = (gps.lon - lonD) * 60.0;
            if (lonM < 0) lonM = -lonM;
            if (gps.valid) snprintf(tag, sizeof(tag), "OK");
            else if (gps.source == GPS_SRC_LBS) snprintf(tag, sizeof(tag), "LBS%dm", gps.accM);
            else snprintf(tag, sizeof(tag), "LAST");
            snprintf(resp, sizeof(resp),
                     "sa,27 https://maps.google.com/maps?q=N%%20%d%%20%.6f%%20E%%20%d%%20%.6f#%s",
                     latD < 0 ? -latD : latD, latM, lonD < 0 ? -lonD : lonD, lonM, tag);
        } else {
            snprintf(resp, sizeof(resp), "sa,27 NO FIX");
        }
        break;
    }

    /* --- Code 29: Query combined device info (IMEI, ICCID, CSQ, satellites, Server, ACC) --- */
    case 29:
        {
            char imei[32] = {0};
            char iccid[32] = {0};
            uint8_t csq = 0;
            GpsSnapshot_t gps = {0};
            int acc = 0;
            int bakFlash = 0;
            int bakCount = 0;
            uint32_t bakErr = 0;
            const char *conn_str = "";

            HAL_NET_GetImei(imei, sizeof(imei));
            if (HAL_NET_GetIccid(iccid, sizeof(iccid)) != 0) {
                strncpy(iccid, "UNKNOWN_SIM", sizeof(iccid) - 1);
            }
            HAL_NET_GetCsq(&csq);
            GPS_Snapshot(&gps);
            acc = HAL_GPIO_Read(GPIO_ACC_IN);
            acc = (acc < 0) ? -1 : (acc == 0) ? 1 : 0; /* -1 = ACC pin read failed */
            conn_str = (Network_IsConnected() && NASA_IsSessionActive()) ? "da ket noi" : "chua ket noi";

            /* FL: external flash detected (1/0); BK: backup storage (F = flash, E = EFS)
             * + number of slots waiting to replay; ERR: flash write failures since boot */
            Backup_GetStatus(&bakFlash, &bakCount, &bakErr);
            snprintf(resp, sizeof(resp),
                     NASA_DEVICE_NAME " %s %s GSM: %u GPS: %d %s %d %s %d FL:%d BK:%c%d ERR:%lu SIM:%d",
                     imei, iccid, (unsigned)csq, gps.satellites,
                     CFG_GetServerHost(), CFG_GetServerPort(),
                     conn_str, acc,
                     EN25_IsReady(), bakFlash ? 'F' : 'E', bakCount, (unsigned long)bakErr,
                     SIM_IsReady());
        }
        break;

    /* --- Code 32: Set / read scheduled device reset (day count, reset hour) --- */
    case 32:
        if (isSet) {
            if (!NextToken(&save, a, sizeof(a)) || !NextToken(&save, b, sizeof(b))) {
                Reply(reply, ctx, src, "ERROR"); return;
            }
            CFG_SetResetSchedule(atoi(a), atoi(b));
            CFG_Save();
        }
        snprintf(resp, sizeof(resp), "sa,32 lich reset lai thiet bi: %d,%d",
                 CFG_Get()->resetEveryDays, CFG_Get()->resetAtHour);
        break;

    /* --- Code 33: Remote firmware upgrade (FOTA via URL) --- */
    case 33:
        if (isSet) {
            if (!CFG_CanChangeProtected(src, fromPhone)) { Deny(reply, ctx, src); return; }
            if (StartFota(save, src, fromPhone, resp, sizeof(resp)))
                snprintf(resp, sizeof(resp), "dang update firmware");
        } else {
            snprintf(resp, sizeof(resp), "sa,33 firmware: %s%s", NASA_FW_CODE,
                     FOTA_IsBusy() ? " (dang update)" : "");
        }
        break;

    /* --- Code 34: Clear trip backup buffer in Flash --- */
    case 34:
        if (isSet) {
            NASA_ClearBackup();
            snprintf(resp, sizeof(resp), "dang xoa du lieu hanh trinh");
        }
        break;

    /* --- Code 35: Clear all config data & Flash backup --- */
    case 35:
        if (isSet) {
            NASA_ClearAllData();
            snprintf(resp, sizeof(resp), "dang xoa tat ca du lieu");
        }
        break;

    /* --- Code 37: SMS forward command (used to check SIM phone number / top-up) --- */
    case 37:
        if (isSet) {
            if (!NextToken(&save, a, sizeof(a)) || !NextToken(&save, b, sizeof(b))) {
                Reply(reply, ctx, src, "ERROR"); return;
            }
            HAL_SMS_Send(a, b);
            snprintf(resp, sizeof(resp), "%s", b);
        }
        break;

    /* --- Code 40: Lock / unlock protected device configuration --- */
    case 40:
        if (isSet) {
            if (!NextToken(&save, a, sizeof(a))) { Reply(reply, ctx, src, "ERROR"); return; }
            if (!CFG_CanChangeProtected(src, fromPhone) && strcmp(a, "open") == 0) {
                if (!CFG_IsAuthPhone(fromPhone) && !(src && strcmp(src, "SERVER") == 0)) {
                    Deny(reply, ctx, src); return;
                }
            }
            if (strcmp(a, "close") == 0) CFG_SetLocked(1);
            else if (strcmp(a, "open") == 0) CFG_SetLocked(0);
            CFG_Save();
        }
        snprintf(resp, sizeof(resp), "sa,40 thiet bi %s",
                 CFG_IsLocked() ? "da khoa cau hinh" : "da mo khoa cau hinh");
        break;

    /* --- Code 41: Restore original factory defaults --- */
    case 41:
        if (isSet) {
            if (CFG_IsLocked()) {
                if (!CFG_IsAuthPhone(fromPhone) && !(src && (strcmp(src, "SERVER") == 0 ||
                                                             strcmp(src, "COM") == 0))) {
                    Deny(reply, ctx, src); return;
                }
            }
            CFG_FactoryReset();
            snprintf(resp, sizeof(resp), "khoi phuc cai dat mac dinh ban dau");
        }
        break;

    /* --- Code 42: Deep sleep to save battery: na,42,<0|1>[,<wait minutes>[,<periodic wake minutes>]]
     *     full wake on ACC on / vibration; periodic wake sends 1 position message then sleeps again,
     *     0 = disable periodic wake (default 360 minutes = 6 hours, 5..1440 minutes) --- */
    case 42:
        if (isSet) {
            int delayMin = -1, wakeMin = -1;
            char c[16];
            if (!NextToken(&save, a, sizeof(a))) { Reply(reply, ctx, src, "ERROR"); return; }
            if (NextToken(&save, b, sizeof(b)) && b[0]) delayMin = atoi(b);
            if (NextToken(&save, c, sizeof(c)) && c[0]) wakeMin = atoi(c);
            CFG_SetSleep(atoi(a), (delayMin >= 0) ? delayMin * 60 : -1, (wakeMin >= 0) ? wakeMin * 60 : -1);
            CFG_Save();
        }
        {
            char vbuf[64];
            char wbuf[24];
            NASA_FormatVoltage(vbuf, sizeof(vbuf));
            if (CFG_GetSleepWakeSec() > 0) snprintf(wbuf, sizeof(wbuf), "%d phut", CFG_GetSleepWakeSec() / 60);
            else snprintf(wbuf, sizeof(wbuf), "tat");
            snprintf(resp, sizeof(resp), "sa,42 ngu sau: %s, cho %d phut, thuc dinh ky %s, thuc khi ACC bat / rung, dang %s, acquy %s",
                     CFG_GetSleepEnabled() ? "bat" : "tat",
                     CFG_GetSleepDelaySec() / 60, wbuf,
                     NASA_IsSleeping() ? "ngu" : (NASA_IsPeriodicWake() ? "thuc dinh ky" :
                     (NASA_IsMovingNoAcc() ? "thuc (xe di chuyen khi tat ACC)" : "thuc")),
                     vbuf);
        }
        break;

    /* --- Code 43: LIS3DSH accelerometer:
     *     sa,43                                              vibration / tilt wake config + sensor health
     *     na,43,<0|1>[,<+mg>[,<interrupt count>[,<window seconds>]]]   disable / enable vibration wake, sensitivity (saved)
     *     na,43,off | na,43,on                               fully disable / re-enable the sensor (saved) --- */
    case 43:
    {
        int thrMg = 0, present;
        int justOn = 0;

        if (isSet) {
            char *p;
            if (!NextToken(&save, a, sizeof(a)) || !a[0]) { Reply(reply, ctx, src, "ERROR"); return; }
            /* Lowercase, strip trailing whitespace / CR LF / '#' (SMS) to match keywords */
            for (p = a; *p; p++) {
                if (*p <= ' ' || *p == '#') { *p = '\0'; break; }
                if (*p >= 'A' && *p <= 'Z') *p = (char)(*p - 'A' + 'a');
            }
            if (strcmp(a, "off") == 0 || strcmp(a, "on") == 0) {
                justOn = (strcmp(a, "on") == 0);
                CFG_SetAccelEnabled(justOn);
                CFG_Save();
                NASA_AccelPowerRequest();
            } else if (strcmp(a, "0") == 0 || strcmp(a, "1") == 0) {
                int deltaMg = -1, events = -1, windowSec = -1;
                if (NextToken(&save, b, sizeof(b)) && b[0]) deltaMg = atoi(b);
                if (NextToken(&save, b, sizeof(b)) && b[0]) events = atoi(b);
                if (NextToken(&save, b, sizeof(b)) && b[0]) windowSec = atoi(b);
                CFG_SetMotionWake(atoi(a), deltaMg, events, windowSec);
                CFG_Save();
            } else {
                Reply(reply, ctx, src, "ERROR");
                return;
            }
        }
        present = NASA_MotionInfo(&thrMg);
        {
            char st[260];
            int mode = LIS3DSH_MotionLastMode();
            /* 3truc = +-threshold on all 3 axes (SM2); abs = gravity axis only (SM1, fallback) */
            const char *modeStr = (mode == LIS3DSH_MOTION_DELTA) ? "3truc" :
                                  (mode == LIS3DSH_MOTION_ABS) ? "abs" : "-";

            /* Just na,43,on: nasa_reporter re-inits on the next loop */
            if (justOn) snprintf(st, sizeof(st), "dang bat lai");
            else (void)NASA_AccelStatus(st, sizeof(st));
            snprintf(resp, sizeof(resp),
                     "sa,43 rung: %s%s, nguong +%dmg (nap %dmg %s), %d ngat/%ds, nghieng %ddo; cam bien: %s%s",
                     CFG_GetMotionWakeEnabled() ? "bat" : "tat", present ? "" : " (khong INT1)",
                     CFG_GetMotionDeltaMg(), thrMg, modeStr, CFG_GetMotionEvents(), CFG_GetMotionWindowSec(),
                     MOTION_TILT_DEG, st, NASA_IsSleeping() ? " (dang ngu, khong kiem tra)" : "");
        }
        break;
    }

    /* --- Invalid command code --- */
    default:
        snprintf(resp, sizeof(resp), "ERROR ma lenh khong ho tro");
        break;
    }

    if (resp[0]) Reply(reply, ctx, src, resp);
}

