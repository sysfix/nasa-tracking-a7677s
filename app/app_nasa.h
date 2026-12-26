#ifndef APP_NASA_H
#define APP_NASA_H

void NASA_Init(void);
void NASA_RunStep(void);
void NASA_SetAcc(int accVal);
int  NASA_IsSessionActive(void);
float NASA_GetVoltage(void);
/** Record the cause (RST_CAUSE_*) then software-reset; the next boot reports R-x.<cause> */
void NASA_SysReset(int cause);
/** Record the cause only (when reset comes from the hardware watchdog; does not call SysReset) */
void NASA_SaveResetCause(int cause);
/** 1 = last measurement hit the ADC ceiling: actual voltage >= reported value */
int NASA_IsVoltageSaturated(void);
/** Voltage as text for messages ("27.6V" / ">=27.6V" / "?V") */
void NASA_FormatVoltage(char *buf, int len);

/** cmd 39: 2=location (frame2), 7=sensor/backup */
void NASA_RequestImmediate(int msgType);
/** cmd 12: replay backup (currently sends the entire queue) */
void NASA_RequestReplay(const char *fromDt, const char *toDt);
void NASA_ClearBackup(void);
void NASA_ClearAllData(void);

/** Server sent a line starting with !NASA — handle login ACK */
void NASA_OnServerProtocolLine(const char *line);

/** Frame 5: driver login / logout (cmd 14, 25) */
void NASA_DriverLogin(void);
void NASA_DriverLogout(void);

/**
 * SIM just reinserted / SIM changed (called from another task). NASA task updates ICCID and
 * logs in again so the Server receives the new ICCID.
 */
void NASA_OnSimChanged(const char *iccid);

uint32_t NASA_GetNextMessageId(void);
void NASA_FeedWatchdog(void);
int  NASA_IsWatchdogTimeout(void);
/** 1 = NASA_Init finished (backup flash scanned), main task is running its loop */
int  NASA_IsStarted(void);

/** 1 = sleeping to save vehicle battery (GNSS off, LEDs off, tasks loop infrequently) */
int  NASA_IsSleeping(void);
/** 1 = vehicle is being moved with ACC wire off (pushed / towed / carried): report densely, do not sleep */
int  NASA_IsMovingNoAcc(void);
/** 1 = periodic wake while sleeping (send 1 frame then sleep again) */
int  NASA_IsPeriodicWake(void);
/**
 * Request wake from sleep (SMS / command / ACC interrupt). Callable from another task
 * and from a GPIO ISR; reason must be a constant string. If already awake, postpone sleep by
 * SLEEP_EVENT_HOLD_SEC.
 */
void NASA_WakeRequest(const char *reason);
void NASA_AccIrq(void);
/** @return 1 if LIS3DSH + INT1 present; thrMg = threshold from the last arm (mg) */
int  NASA_MotionInfo(int *thrMg);
/** Command na,43,off|on: apply CFG_GetAccelEnabled() (disable / enable LIS3DSH) on the next nasa_reporter loop */
void NASA_AccelPowerRequest(void);
/** LIS3DSH status name: "TAT", "OK", "khong co cam bien", "loi I2C"... */
const char *NASA_AccelStateName(void);
/** Write detailed LIS3DSH status (periodic check + last self-test) into buf; @return length */
int  NASA_AccelStatus(char *buf, int len);

#endif /* APP_NASA_H */
