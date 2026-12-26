#ifndef APP_CFG_H
#define APP_CFG_H

#include <stdint.h>

typedef struct {
    char     serverHost[64];
    int      serverPort;
    char     plate[24];
    int      periodMovingSec;
    int      periodStoppedSec;
    int      accMode;           /* 0=not wired, 1=wired, 2=both */
    int      speedThreshKph;    /* cmd 10 */
    int      silentMode;        /* cmd 11: 0=silent off, 1=on */
    int      doutOn;            /* cmd 16 */
    char     phone1[20];
    char     phone2[20];
    char     phone3[20];
    int      parkConfirmSec;    /* cmd 26 */
    int      resetEveryDays;    /* cmd 32 A */
    int      resetAtHour;       /* cmd 32 B */
    int      configLocked;      /* cmd 40 */
    int      deviceEnabled;     /* cmd 38: 1=on, 0=sleep */
    int      operateDays;       /* number of days already in operation */
    char     driverName[64];
    char     driverLicense[32];
    int      driverLoggedIn;
    int      lastMday;          /* Day of the most recent odometer reset */
    int      gnssMode;          /* cmd 3: 1=GPS+BDS+QZSS, 2=BDS, 3=GPS+QZSS */
    int      sleepEnabled;      /* cmd 42: sleep to save vehicle battery when ACC is off */
    int      sleepDelaySec;     /* cmd 42: how long ACC off + stationary before sleep */
    int      sleepWakeSec;      /* cmd 42: while sleeping, how often to wake and send position, 0 = off */
    int      motionWakeOff;     /* cmd 43: 1 = do not wake on vibration (LIS3DSH) */
    int      motionDeltaMg;     /* cmd 43: threshold = largest axis while stationary + this many mg */
    int      motionEvents;      /* cmd 43: number of vibration interrupts ... */
    int      motionWindowSec;   /* cmd 43: ... within this many seconds to wake */
    int      accelOff;          /* na,43,off: 1 = fully disable the LIS3DSH accelerometer */
} AppConfig_t;

typedef struct {
    char     imei[32];
    char     serialNum[32];
    char     hwVer[16];
    char     fwVer[16];
    char     activationCode[32];
    uint32_t calibVoltageMv;
} FactoryConfig_t;

void CFG_Init(void);
void CFG_Load(void);
int  CFG_Save(void);
void CFG_FactoryReset(void);

FactoryConfig_t *CFG_GetFactory(void);
int  CFG_SaveFactory(const FactoryConfig_t *fcfg);

AppConfig_t *CFG_Get(void);

const char *CFG_GetServerHost(void);// 
int         CFG_GetServerPort(void);
const char *CFG_GetPlate(void);
int         CFG_GetPeriodMoving(void);
int         CFG_GetPeriodStopped(void);
int         CFG_GetAccMode(void);
int         CFG_GetSpeedThresh(void);
int         CFG_GetSilentMode(void);
int         CFG_GetGnssMode(void);
int         CFG_GetDout(void);
int         CFG_GetParkConfirmSec(void);
int         CFG_IsLocked(void);
int         CFG_IsDeviceEnabled(void);
int         CFG_IsDriverLoggedIn(void);
const char *CFG_GetDriverName(void);
const char *CFG_GetDriverLicense(void);
const char *CFG_GetPhone(int index); /* 1..3 */
int         CFG_GetSleepEnabled(void);
int         CFG_GetSleepDelaySec(void);
int         CFG_GetSleepWakeSec(void);
int         CFG_GetMotionWakeEnabled(void);
int         CFG_GetAccelEnabled(void);
int         CFG_GetMotionDeltaMg(void);
int         CFG_GetMotionEvents(void);
int         CFG_GetMotionWindowSec(void);

int  CFG_IsAuthPhone(const char *phone);
int  CFG_CanChangeProtected(const char *src, const char *fromPhone);

void CFG_SetServer(const char *host, int port);
void CFG_SetPlate(const char *plate);
void CFG_SetPeriod(int moving, int stopped);
void CFG_SetAccMode(int mode);
void CFG_SetGnssMode(int mode);
void CFG_SetSpeedThresh(int kph);
void CFG_SetSilentMode(int on);
void CFG_SetDout(int on);
void CFG_SetPhone(int index, const char *phone);
void CFG_SetParkConfirmSec(int sec);
void CFG_SetResetSchedule(int days, int hour);
void CFG_SetLocked(int locked);
void CFG_SetDeviceEnabled(int enabled);
/** Battery-saving sleep (command 42). delaySec / wakeSec < 0 = leave unchanged; values outside the allowed range are clamped */
void CFG_SetSleep(int enabled, int delaySec, int wakeSec);
/** Parameter < 0 = leave unchanged */
void CFG_SetMotionWake(int enabled, int deltaMg, int events, int windowSec);
void CFG_SetAccelEnabled(int enabled);
void CFG_SetDriver(const char *name, const char *license, int loggedIn);
void CFG_FlushDirty(void); /* flush deferred driver/config dirty flag */

#endif /* APP_CFG_H */
