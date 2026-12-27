/**
 * @file drv_lis3dsh.c
 * @brief LIS3DSH (ST) 3-axis accelerometer over I2C
 *
 * Note: This file does NOT #include simcom_api.h directly.
 * All hardware interaction goes through the HAL layer.
 *
 * Default config: +-2 g (0.06 mg/LSB), 50 Hz anti-alias filter, BDU,
 * ODR = LIS3DSH_ODR (app_config.h). Interrupt is used only for vibration detection while asleep
 * (LIS3DSH_MotionArm: SM2 DELTA mode, fallback SM1 ABS mode).
 */
#include "hal/hal_log.h"
#include "hal/hal_os.h"
#include "hal/hal_i2c.h"
#include "app_config.h"
#include "drv_lis3dsh.h"
#include <string.h>

#define LIS3DSH_MG_NUM 6   /* +-2 g: 0.06 mg/LSB = 6/100 */
#define LIS3DSH_MG_DEN 100

static uint8_t s_addr = 0;
static int     s_isInitialized = 0;
static int     s_fifoOn = 0;      /* FIFO stream (LIS3DSH_ReadAvgXYZ); off during self-test / SM load */
static int     s_stRc = -2;       /* last self-test result, -2 = not run yet */
static int16_t s_stDelta[3] = {0, 0, 0};
static int s_motionMode = LIS3DSH_MOTION_NONE;     /* currently armed */
static int s_motionLastMode = LIS3DSH_MOTION_NONE; /* last successful arm */

static int ReadReg(uint8_t reg, uint8_t *buf, uint16_t len)
{
    return HAL_I2C_ReadReg(LIS3DSH_I2C_CHANNEL, s_addr, reg, buf, len);
}

static int WriteReg(uint8_t reg, uint8_t val)
{
    return HAL_I2C_WriteReg(LIS3DSH_I2C_CHANNEL, s_addr, reg, &val, 1);
}

/** Try WHO_AM_I at address addr7; @return 0 if it is an LIS3DSH */
static int Probe(uint8_t addr7)
{
    uint8_t id = 0;

    if (HAL_I2C_ReadReg(LIS3DSH_I2C_CHANNEL, addr7, LIS3DSH_REG_WHO_AM_I, &id, 1) != 0) {
        HAL_LOG("[LIS3DSH] addr 0x%02X: no ACK", addr7);
        return -1;
    }
    if (id != LIS3DSH_WHO_AM_I_VAL) {
        HAL_LOG("[LIS3DSH] addr 0x%02X: WHO_AM_I=0x%02X (expect 0x%02X)", addr7, id, LIS3DSH_WHO_AM_I_VAL);
        return -1;
    }
    return 0;
}

/** Enable / disable FIFO stream; @return 0 on success */
static int FifoSet(int on)
{
    if (on == s_fifoOn) return 0;
    if (on) {
        if (WriteReg(LIS3DSH_REG_FIFO_CTRL, LIS3DSH_FIFO_STREAM) != 0 ||
            WriteReg(LIS3DSH_REG_CTRL_REG6, LIS3DSH_CTRL6_ADD_INC | LIS3DSH_CTRL6_FIFO_EN) != 0) return -1;
    } else {
        /* Bypass clears FIFO; OUT_x is the newest sample again (self-test / SM read STATUS) */
        if (WriteReg(LIS3DSH_REG_FIFO_CTRL, LIS3DSH_FIFO_BYPASS) != 0 ||
            WriteReg(LIS3DSH_REG_CTRL_REG6, LIS3DSH_CTRL6_ADD_INC) != 0) return -1;
    }
    s_fifoOn = on;
    return 0;
}

/** Wait for a new XYZ set (STATUS.ZYXDA) then read; @return 0 on success */
static int ReadFreshXYZ(int16_t mg[3])
{
    int i;
    uint8_t st = 0;

    for (i = 0; i < 100; i++) { /* at most 500 ms, enough for ODR >= 3.125 Hz */
        if (ReadReg(LIS3DSH_REG_STATUS, &st, 1) != 0) return -1;
        if (st & LIS3DSH_STATUS_ZYXDA) return LIS3DSH_ReadXYZ(mg);
        HAL_OS_TaskSleep(1);
    }
    return -1;
}

/** Average n new samples; @return 0 on success */
static int AverageXYZ(int n, int32_t avg[3])
{
    int i, k;
    int16_t mg[3];

    avg[0] = avg[1] = avg[2] = 0;
    for (i = 0; i < n; i++) {
        if (ReadFreshXYZ(mg) != 0) return -1;
        for (k = 0; k < 3; k++) avg[k] += mg[k];
    }
    for (k = 0; k < 3; k++) avg[k] /= n;
    return 0;
}

int LIS3DSH_Init(void)
{
    uint8_t ctrl4 = (uint8_t)((LIS3DSH_ODR << 4) | LIS3DSH_CTRL4_BDU | LIS3DSH_CTRL4_XYZ_EN);
    uint8_t rb = 0;

    s_isInitialized = 0;
    s_fifoOn = 0; /* soft reset below returns FIFO to bypass */
    s_motionMode = LIS3DSH_MOTION_NONE;
    if (HAL_I2C_Init(LIS3DSH_I2C_CHANNEL, 1) != 0) {
        HAL_LOG("[LIS3DSH] HAL_I2C_Init failed! channel=%d", LIS3DSH_I2C_CHANNEL);
        return -1;
    }

    /* RV26 board: SEL tied to GND (0x1E, confirmed in logs). Still try 0x1D for other boards */
    if (Probe(LIS3DSH_ADDR_SEL_LOW) == 0) {
        s_addr = LIS3DSH_ADDR_SEL_LOW;
    } else if (Probe(LIS3DSH_ADDR_SEL_HIGH) == 0) {
        s_addr = LIS3DSH_ADDR_SEL_HIGH;
    } else {
        HAL_LOG("[LIS3DSH] not found on I2C channel %d", LIS3DSH_I2C_CHANNEL);
        return -1;
    }

    /* Soft reset (POR) to clear leftover config / state machine */
    (void)WriteReg(LIS3DSH_REG_CTRL_REG3, LIS3DSH_CTRL3_STRT);
    HAL_OS_TaskSleep(10);

    if (WriteReg(LIS3DSH_REG_CTRL_REG5, LIS3DSH_CTRL5_BW_50HZ) != 0 ||  /* +-2 g, 4-wire, ST off */
        WriteReg(LIS3DSH_REG_CTRL_REG6, LIS3DSH_CTRL6_ADD_INC) != 0 || /* FIFO off, auto-increment address */
        WriteReg(LIS3DSH_REG_CTRL_REG3, 0x00) != 0 ||                  /* interrupts not used yet */
        WriteReg(LIS3DSH_REG_CTRL_REG4, ctrl4) != 0) {
        HAL_LOG("[LIS3DSH] config write failed");
        return -1;
    }
    if (ReadReg(LIS3DSH_REG_CTRL_REG4, &rb, 1) != 0 || rb != ctrl4) {
        HAL_LOG("[LIS3DSH] CTRL_REG4 readback 0x%02X != 0x%02X", rb, ctrl4);
        return -1;
    }

    s_isInitialized = 1;
    HAL_LOG("[LIS3DSH] OK addr=0x%02X ch=%d CTRL4=0x%02X", s_addr, LIS3DSH_I2C_CHANNEL, ctrl4);
    return 0;
}

int LIS3DSH_PowerDown(void)
{
    s_isInitialized = 0;
    s_fifoOn = 0;
    if (s_addr == 0) { /* never initialized (disabled since boot) */
        if (HAL_I2C_Init(LIS3DSH_I2C_CHANNEL, 1) != 0) return -1;
        if (Probe(LIS3DSH_ADDR_SEL_LOW) == 0) s_addr = LIS3DSH_ADDR_SEL_LOW;
        else if (Probe(LIS3DSH_ADDR_SEL_HIGH) == 0) s_addr = LIS3DSH_ADDR_SEL_HIGH;
        else return -1;
    }
    (void)WriteReg(LIS3DSH_REG_CTRL_REG1, 0x00); /* disable SM1 */
    (void)WriteReg(LIS3DSH_REG_CTRL_REG2, 0x00); /* disable SM2 */
    if (WriteReg(LIS3DSH_REG_CTRL_REG3, LIS3DSH_CTRL3_STRT) != 0) return -1; /* soft reset */
    HAL_OS_TaskSleep(10);
    /* After reset CTRL_REG4 = 0x07 (ODR power-down); write again to be sure */
    if (WriteReg(LIS3DSH_REG_CTRL_REG4, LIS3DSH_CTRL4_XYZ_EN) != 0) return -1;
    return 0;
}

int LIS3DSH_IsReady(void)
{
    return s_isInitialized;
}

int LIS3DSH_ReadXYZ(int16_t mg[3])
{
    uint8_t raw[6];
    int k;

    if (!s_isInitialized || !mg) return -1;
    /* ADD_INC = 1: read 6 consecutive bytes OUT_X_L..OUT_Z_H */
    if (ReadReg(LIS3DSH_REG_OUT_X_L, raw, sizeof(raw)) != 0) return -1;
    for (k = 0; k < 3; k++) {
        int16_t v = (int16_t)((uint16_t)raw[2 * k] | ((uint16_t)raw[2 * k + 1] << 8));
        mg[k] = (int16_t)((int32_t)v * LIS3DSH_MG_NUM / LIS3DSH_MG_DEN);
    }
    return 0;
}

uint8_t LIS3DSH_GetAddr(void)
{
    return s_addr;
}

/**
 * Runtime quick check: chip still replies, WHO_AM_I is correct, CTRL_REG4 still
 * has the LIS3DSH_Init config (undervoltage that self-resets the chip to power-down leaves
 * CTRL_REG4 = 0x07), and read 1 XYZ sample. When FIFO is on, the sample read is the
 * oldest in the FIFO (TurnPoll loses 1 sample, no impact).
 */
int LIS3DSH_Check(Lis3dshCheck_t *out)
{
    uint8_t ctrl4 = (uint8_t)((LIS3DSH_ODR << 4) | LIS3DSH_CTRL4_BDU | LIS3DSH_CTRL4_XYZ_EN);
    uint8_t id = 0, rb = 0, raw[6];
    Lis3dshCheck_t c;
    int k;

    memset(&c, 0, sizeof(c));
    c.whoAmI = -1;
    c.ctrl4 = -1;
    if (out) *out = c;
    if (!s_isInitialized || s_addr == 0) return LIS3DSH_CHECK_I2C;
    if (ReadReg(LIS3DSH_REG_WHO_AM_I, &id, 1) != 0) return LIS3DSH_CHECK_I2C;
    c.whoAmI = id;
    if (out) *out = c;
    if (id != LIS3DSH_WHO_AM_I_VAL) return LIS3DSH_CHECK_ID;
    if (ReadReg(LIS3DSH_REG_CTRL_REG4, &rb, 1) != 0) return LIS3DSH_CHECK_I2C;
    c.ctrl4 = rb;
    if (out) *out = c;
    if (rb != ctrl4) return LIS3DSH_CHECK_CONFIG;
    if (ReadReg(LIS3DSH_REG_OUT_X_L, raw, sizeof(raw)) != 0) return LIS3DSH_CHECK_I2C;
    for (k = 0; k < 3; k++) {
        c.raw[k] = (int16_t)((uint16_t)raw[2 * k] | ((uint16_t)raw[2 * k + 1] << 8));
        c.mg[k] = (int16_t)((int32_t)c.raw[k] * LIS3DSH_MG_NUM / LIS3DSH_MG_DEN);
    }
    if (out) *out = c;
    return LIS3DSH_CHECK_OK;
}

int LIS3DSH_GetLastSelfTest(int16_t deltaMg[3])
{
    if (deltaMg) memcpy(deltaMg, s_stDelta, sizeof(s_stDelta));
    return s_stRc;
}

/**
 * Average samples currently in the FIFO (at most 32 samples = 1.28 s at 25 Hz), then
 * drain it. Call steadily every ~1 s for a value with road vibration filtered.
 * First call (or after self-test / SM load) only enables FIFO, returns count = 0.
 * @return 0 on success (count = sample count, mg valid only when count > 0)
 */
int LIS3DSH_ReadAvgXYZ(int32_t mg[3], int *count)
{
    uint8_t src = 0, raw[6];
    int32_t sum[3] = {0, 0, 0};
    int n, i, k;

    if (count) *count = 0;
    if (!s_isInitialized || !mg) return -1;
    if (!s_fifoOn) return FifoSet(1);
    if (ReadReg(LIS3DSH_REG_FIFO_SRC, &src, 1) != 0) return -1;
    n = src & LIS3DSH_FIFO_SRC_FSS;
    if (src & LIS3DSH_FIFO_SRC_OVRN) n = LIS3DSH_FIFO_DEPTH;
    for (i = 0; i < n; i++) {
        /* Each 6-byte read takes the oldest sample from the FIFO */
        if (ReadReg(LIS3DSH_REG_OUT_X_L, raw, sizeof(raw)) != 0) return -1;
        for (k = 0; k < 3; k++) {
            sum[k] += (int16_t)((uint16_t)raw[2 * k] | ((uint16_t)raw[2 * k + 1] << 8));
        }
    }
    if (n == 0) return 0;
    for (k = 0; k < 3; k++) mg[k] = sum[k] / n * LIS3DSH_MG_NUM / LIS3DSH_MG_DEN;
    if (count) *count = n;
    return 0;
}

/**
 * Positive self-test: measure mean difference (ST on) - (ST off).
 * Datasheet only gives typical values (+-2 g: X/Y ~140 mg, Z ~590 mg), no
 * min/max, so here it is treated as pass only when within [1/2, 2] times those values.
 * Run at ODR 100 Hz and wait >= 20 samples after each mode change: at 25 Hz, waiting
 * 100 ms (~2 samples) left dX/dY oscillating -200..-320 mg between boots.
 * @return 0 if pass, 1 if out of range, -1 if read error
 */
static int SelfTestRun(int16_t deltaMg[3])
{
    static const int32_t typ[3] = {140, 140, 590};
    uint8_t ctrl4 = (uint8_t)((LIS3DSH_ODR << 4) | LIS3DSH_CTRL4_BDU | LIS3DSH_CTRL4_XYZ_EN);
    uint8_t ctrl4St = (uint8_t)((LIS3DSH_ODR_100HZ << 4) | LIS3DSH_CTRL4_BDU | LIS3DSH_CTRL4_XYZ_EN);
    int32_t base[3], st[3];
    int k, rc = 0;

    if (!s_isInitialized) return -1;
    if (FifoSet(0) != 0) return -1;
    if (WriteReg(LIS3DSH_REG_CTRL_REG4, ctrl4St) != 0) return -1;
    HAL_OS_TaskSleep(40); /* 200 ms: discard samples still in transition */
    if (AverageXYZ(10, base) != 0) rc = -1;
    if (rc == 0 && WriteReg(LIS3DSH_REG_CTRL_REG5, LIS3DSH_CTRL5_BW_50HZ | LIS3DSH_CTRL5_ST_POS) != 0) rc = -1;
    if (rc == 0) {
        HAL_OS_TaskSleep(40);
        if (AverageXYZ(10, st) != 0) rc = -1;
    }
    (void)WriteReg(LIS3DSH_REG_CTRL_REG5, LIS3DSH_CTRL5_BW_50HZ);
    HAL_OS_TaskSleep(40);
    (void)WriteReg(LIS3DSH_REG_CTRL_REG4, ctrl4);
    if (rc != 0) return -1;

    for (k = 0; k < 3; k++) {
        int32_t d = st[k] - base[k];
        if (deltaMg) deltaMg[k] = (int16_t)d;
        if (d < 0) d = -d;
        if (d < typ[k] / 2 || d > typ[k] * 2) rc = 1;
    }
    return rc;
}

/** Self-test, store result for LIS3DSH_GetLastSelfTest; @return 0 pass, 1 out of range, -1 error */
int LIS3DSH_SelfTest(int16_t deltaMg[3])
{
    int16_t d[3] = {0, 0, 0};
    int rc = SelfTestRun(d);

    s_stRc = rc;
    memcpy(s_stDelta, d, sizeof(d));
    if (deltaMg) memcpy(deltaMg, d, sizeof(d));
    return rc;
}

int LIS3DSH_ReadGravity(int32_t mg[3], int n)
{
    if (!s_isInitialized || !mg || n <= 0) return -1;
    if (FifoSet(0) != 0) return -1;
    return AverageXYZ(n, mg);
}

/*
 * Motion detection by state machine -> INT1 (latched, active low).
 *
 * Datasheet does not describe opcodes; the program follows the ST wake-up example
 * (AN3393): STx_1 = 0x05 (reset NOP, next GNTH1: one axis |a| > THRS1),
 * STx_2 = 0x11 (CONT: raise interrupt then run again), MASK = +-X +-Y +-Z, SETTx.SITR.
 * 8-bit threshold versus FS/128 (+-2 g: 15.6 mg/LSB).
 *
 * DELTA mode (preferred): SM2 reads data after constant-shift subtraction (SETT2.RADI,
 * CS_X/Y/Z = gravity while stationary), so all 3 axes trip on deltaMg: a vehicle
 * pushed / towed horizontally is also detected. D_CS bit meaning and CS scale
 * could not be confirmed against the original document, so on arm a 2-step self-check runs on the chip:
 *   1. CS = 0, threshold = half of the largest axis: the gravity axis MUST interrupt
 *      (proves SM2 + INT1 run and compare data after CS);
 *   2. CS = gravity, same threshold: while stationary it MUST NOT interrupt
 *      (proves CS sign and scale are correct).
 * Try both D_CS values; if neither passes, fall back to ABS mode.
 *
 * ABS mode (fallback, old method): SM1 compares absolute values including gravity, threshold =
 * largest axis while stationary + deltaMg, so only the gravity axis trips.
 */
#define LIS3DSH_THRS_UMG 15625 /* micro-g / LSB of threshold / CS at +-2 g */
#define LIS3DSH_SM_CHECK_TICKS 40 /* 200 ms = 5 samples at 25 Hz for each self-check step */

static const uint8_t s_smProg[2] = {0x05, 0x11};

static int32_t MgToThrLsb(int32_t mg)
{
    int32_t v = (mg * 1000 + (mg >= 0 ? LIS3DSH_THRS_UMG / 2 : -LIS3DSH_THRS_UMG / 2)) / LIS3DSH_THRS_UMG;
    return v;
}

static int32_t ClampI32(int32_t v, int32_t lo, int32_t hi)
{
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

/** Load SM2 (while disabled) with threshold / CS / SETT2 then enable; @return 0 on success */
static int Sm2Load(uint8_t thr, const int8_t cs[3], uint8_t sett2)
{
    uint8_t dummy;

    if (WriteReg(LIS3DSH_REG_CTRL_REG2, 0x00) != 0) return -1;
    if (WriteReg(LIS3DSH_REG_ST2_1, s_smProg[0]) != 0 ||
        WriteReg(LIS3DSH_REG_ST2_1 + 1, s_smProg[1]) != 0 ||
        WriteReg(LIS3DSH_REG_THRS1_2, thr) != 0 ||
        WriteReg(LIS3DSH_REG_MASK2_B, LIS3DSH_MASK_XYZ) != 0 ||
        WriteReg(LIS3DSH_REG_MASK2_A, LIS3DSH_MASK_XYZ) != 0 ||
        WriteReg(LIS3DSH_REG_SETT2, sett2) != 0 ||
        WriteReg(LIS3DSH_REG_CS_X, (uint8_t)cs[0]) != 0 ||
        WriteReg(LIS3DSH_REG_CS_X + 1, (uint8_t)cs[1]) != 0 ||
        WriteReg(LIS3DSH_REG_CS_X + 2, (uint8_t)cs[2]) != 0 ||
        WriteReg(LIS3DSH_REG_CTRL_REG3, LIS3DSH_CTRL3_INT1_EN) != 0) {
        return -1;
    }
    (void)ReadReg(LIS3DSH_REG_OUTS2, &dummy, 1); /* clear old interrupt */
    return WriteReg(LIS3DSH_REG_CTRL_REG2, LIS3DSH_CTRL2_SM2_EN);
}

/** Wait a few samples then see whether SM2 interrupted (reading OUTS2 also clears); @return 1 yes, 0 no, -1 error */
static int Sm2Fired(void)
{
    uint8_t stat = 0, outs = 0;

    HAL_OS_TaskSleep(LIS3DSH_SM_CHECK_TICKS);
    if (ReadReg(LIS3DSH_REG_STAT, &stat, 1) != 0) return -1;
    if (ReadReg(LIS3DSH_REG_OUTS2, &outs, 1) != 0) return -1;
    return ((stat & LIS3DSH_STAT_INT_SM2) || outs != 0) ? 1 : 0;
}

/** DELTA mode on SM2; @return 0 if self-check passed and deltaMg threshold is loaded */
static int ArmDelta(const int32_t g[3], int32_t maxAbs, int deltaMg, int *thrMg)
{
    static const uint8_t setts[2] = {
        LIS3DSH_SETT2_RADI | LIS3DSH_SETT2_D_CS | LIS3DSH_SETT2_SITR,
        LIS3DSH_SETT2_RADI | LIS3DSH_SETT2_SITR
    };
    const int8_t zero[3] = {0, 0, 0};
    int8_t cs[3];
    uint8_t thrCheck = (uint8_t)ClampI32(MgToThrLsb(maxAbs / 2), 1, 127);
    uint8_t thr = (uint8_t)ClampI32(MgToThrLsb(deltaMg), 1, 127);
    int i, k, f1, f2;

    for (k = 0; k < 3; k++) cs[k] = (int8_t)ClampI32(MgToThrLsb(g[k]), -128, 127);

    for (i = 0; i < 2; i++) {
        if (Sm2Load(thrCheck, zero, setts[i]) != 0) return -1;
        f1 = Sm2Fired();
        if (Sm2Load(thrCheck, cs, setts[i]) != 0) return -1;
        f2 = Sm2Fired();
        HAL_LOG("[LIS3DSH] SM2 check SETT2=0x%02X: CS=0 fired=%d (need 1), CS=g fired=%d (need 0)",
                setts[i], f1, f2);
        if (f1 == 1 && f2 == 0) {
            if (Sm2Load(thr, cs, setts[i]) != 0) return -1;
            if (thrMg) *thrMg = (int)((int32_t)thr * LIS3DSH_THRS_UMG / 1000);
            HAL_LOG("[LIS3DSH] motion armed DELTA: g=(%ld,%ld,%ld) CS=(%d,%d,%d) thr=%d (+-%ld mg all axes)",
                    (long)g[0], (long)g[1], (long)g[2], cs[0], cs[1], cs[2], thr,
                    (long)((int32_t)thr * LIS3DSH_THRS_UMG / 1000));
            return 0;
        }
    }
    (void)WriteReg(LIS3DSH_REG_CTRL_REG2, 0x00);
    return -1;
}

/** ABS mode on SM1 (old method); @return 0 on success */
static int ArmAbs(const int32_t g[3], int32_t maxAbs, int deltaMg, int *thrMg)
{
    const uint8_t *prog = s_smProg;
    uint8_t dummy;
    int32_t thr = ClampI32(MgToThrLsb(maxAbs + deltaMg), 1, 127);

    /* Disable SM before loading the program */
    if (WriteReg(LIS3DSH_REG_CTRL_REG2, 0x00) != 0) return -1;
    if (WriteReg(LIS3DSH_REG_CTRL_REG1, 0x00) != 0) return -1;
    if (WriteReg(LIS3DSH_REG_ST1_1, prog[0]) != 0 ||
        WriteReg(LIS3DSH_REG_ST1_1 + 1, prog[1]) != 0 ||
        WriteReg(LIS3DSH_REG_THRS1_1, (uint8_t)thr) != 0 ||
        WriteReg(LIS3DSH_REG_MASK1_B, LIS3DSH_MASK_XYZ) != 0 ||
        WriteReg(LIS3DSH_REG_MASK1_A, LIS3DSH_MASK_XYZ) != 0 ||
        WriteReg(LIS3DSH_REG_SETT1, LIS3DSH_SETT1_SITR) != 0 ||
        WriteReg(LIS3DSH_REG_CTRL_REG3, LIS3DSH_CTRL3_INT1_EN) != 0) {
        HAL_LOG("[LIS3DSH] SM1 program write failed");
        return -1;
    }
    (void)ReadReg(LIS3DSH_REG_OUTS1, &dummy, 1); /* clear old interrupt */
    if (WriteReg(LIS3DSH_REG_CTRL_REG1, LIS3DSH_CTRL1_SM1_EN) != 0) return -1;

    if (thrMg) *thrMg = (int)(thr * LIS3DSH_THRS_UMG / 1000);
    HAL_LOG("[LIS3DSH] motion armed ABS: g=(%ld,%ld,%ld) thr=%ld (%ld mg, gravity axis only)",
            (long)g[0], (long)g[1], (long)g[2], (long)thr, (long)(thr * LIS3DSH_THRS_UMG / 1000));
    return 0;
}

int LIS3DSH_MotionArm(int deltaMg, int *thrMg)
{
    int32_t g[3];
    int32_t maxAbs = 0;
    int k;

    s_motionMode = LIS3DSH_MOTION_NONE;
    if (!s_isInitialized || deltaMg <= 0) return -1;
    if (FifoSet(0) != 0) return -1;
    if (AverageXYZ(4, g) != 0) return -1;
    for (k = 0; k < 3; k++) {
        int32_t a = g[k] < 0 ? -g[k] : g[k];
        if (a > maxAbs) maxAbs = a;
    }
    (void)WriteReg(LIS3DSH_REG_CTRL_REG1, 0x00); /* SM1 unused in DELTA mode */

    if (ArmDelta(g, maxAbs, deltaMg, thrMg) == 0) {
        s_motionMode = LIS3DSH_MOTION_DELTA;
    } else {
        HAL_LOG("[LIS3DSH] SM2 delta mode not usable -> fallback ABS (SM1)");
        if (ArmAbs(g, maxAbs, deltaMg, thrMg) != 0) {
            HAL_LOG("[LIS3DSH] motion arm failed");
            return -1;
        }
        s_motionMode = LIS3DSH_MOTION_ABS;
    }
    s_motionLastMode = s_motionMode;
    return 0;
}

int LIS3DSH_MotionDisarm(void)
{
    uint8_t dummy;

    s_motionMode = LIS3DSH_MOTION_NONE;
    if (!s_isInitialized) return -1;
    if (WriteReg(LIS3DSH_REG_CTRL_REG1, 0x00) != 0) return -1;
    (void)WriteReg(LIS3DSH_REG_CTRL_REG2, 0x00);
    (void)WriteReg(LIS3DSH_REG_CTRL_REG3, 0x00);
    (void)ReadReg(LIS3DSH_REG_OUTS1, &dummy, 1); /* release INT1 pin back to idle */
    (void)ReadReg(LIS3DSH_REG_OUTS2, &dummy, 1);
    return 0;
}

int LIS3DSH_MotionClear(void)
{
    uint8_t outs = 0;
    uint8_t reg = (s_motionMode == LIS3DSH_MOTION_ABS) ? LIS3DSH_REG_OUTS1 : LIS3DSH_REG_OUTS2;

    if (!s_isInitialized) return -1;
    if (ReadReg(reg, &outs, 1) != 0) return -1;
    return outs;
}

int LIS3DSH_MotionLastMode(void)
{
    return s_motionLastMode;
}
