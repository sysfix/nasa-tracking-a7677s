#ifndef _DRV_LIS3DSH_H_
#define _DRV_LIS3DSH_H_

#include <stdint.h>

/* 7-bit I2C address: SEL/SDO tied to Vdd -> 0x1D, tied to GND -> 0x1E (CS must be tied to Vdd_IO) */
#define LIS3DSH_ADDR_SEL_HIGH   0x1D
#define LIS3DSH_ADDR_SEL_LOW    0x1E
#define LIS3DSH_WHO_AM_I_VAL    0x3F

/* Registers (datasheet DocID022405 Rev 3, Table 15) */
#define LIS3DSH_REG_OUT_T       0x0C
#define LIS3DSH_REG_WHO_AM_I    0x0F
#define LIS3DSH_REG_CTRL_REG4   0x20 /* ODR[7:4] BDU Zen Yen Xen */
#define LIS3DSH_REG_CTRL_REG1   0x21 /* SM1 */
#define LIS3DSH_REG_CTRL_REG2   0x22 /* SM2 */
#define LIS3DSH_REG_CTRL_REG3   0x23 /* DR_EN IEA IEL INT2_EN INT1_EN VFILT - STRT */
#define LIS3DSH_REG_CTRL_REG5   0x24 /* BW[7:6] FSCALE[5:3] ST[2:1] SIM */
#define LIS3DSH_REG_CTRL_REG6   0x25 /* BOOT FIFO_EN WTM_EN ADD_INC ... */
#define LIS3DSH_REG_STATUS      0x27
#define LIS3DSH_REG_OUT_X_L     0x28 /* X/Y/Z L,H contiguous 0x28..0x2D */
#define LIS3DSH_REG_FIFO_CTRL   0x2E /* FMODE[7:5] WTMP[4:0] */
#define LIS3DSH_REG_FIFO_SRC    0x2F /* WTM OVRN EMPTY FSS[4:0] */
#define LIS3DSH_REG_ST1_1       0x40 /* SM1 code ST1_1..ST1_16 (0x40..0x4F, write-only) */
#define LIS3DSH_REG_THRS1_1     0x57
#define LIS3DSH_REG_MASK1_B     0x59
#define LIS3DSH_REG_MASK1_A     0x5A
#define LIS3DSH_REG_SETT1       0x5B
#define LIS3DSH_REG_OUTS1       0x5F /* read = clear SM1 interrupt (latched mode) */
#define LIS3DSH_REG_CS_X        0x13 /* constant shift X/Y/Z 0x13..0x15 (SM2, CS mode), FS/128 / LSB */
#define LIS3DSH_REG_STAT        0x18 /* LONG SYNCW SYNC1 SYNC2 INT_SM1 INT_SM2 DOR DRDY */
#define LIS3DSH_REG_ST2_1       0x60 /* SM2 code ST2_1..ST2_16 (0x60..0x6F) */
#define LIS3DSH_REG_THRS1_2     0x77
#define LIS3DSH_REG_MASK2_B     0x79
#define LIS3DSH_REG_MASK2_A     0x7A
#define LIS3DSH_REG_SETT2       0x7B /* P_DET THR3_SA ABS RADI D_CS THR3_MA R_TAM SITR */
#define LIS3DSH_REG_OUTS2       0x7F /* read = clear SM2 interrupt (latched mode) */

/* ODR (CTRL_REG4[7:4]) */
#define LIS3DSH_ODR_POWER_DOWN  0x0
#define LIS3DSH_ODR_3_125HZ     0x1
#define LIS3DSH_ODR_6_25HZ      0x2
#define LIS3DSH_ODR_12_5HZ      0x3
#define LIS3DSH_ODR_25HZ        0x4
#define LIS3DSH_ODR_50HZ        0x5
#define LIS3DSH_ODR_100HZ       0x6

#define LIS3DSH_CTRL4_BDU       0x08
#define LIS3DSH_CTRL4_XYZ_EN    0x07
#define LIS3DSH_CTRL3_STRT      0x01
#define LIS3DSH_CTRL3_INT1_EN   0x08 /* IEA = 0: active low; IEL = 0: latched */
#define LIS3DSH_CTRL1_SM1_EN    0x01 /* SM1_PIN = 0: route to INT1 */
#define LIS3DSH_CTRL2_SM2_EN    0x01 /* SM2_PIN = 0: route to INT1 */
#define LIS3DSH_SETT1_SITR      0x01
#define LIS3DSH_SETT2_SITR      0x01
#define LIS3DSH_SETT2_D_CS      0x08
#define LIS3DSH_SETT2_RADI      0x10
#define LIS3DSH_STAT_INT_SM2    0x04
#define LIS3DSH_STAT_INT_SM1    0x08
#define LIS3DSH_MASK_XYZ        0xFC /* +-X +-Y +-Z, drop vector V */
#define LIS3DSH_CTRL5_BW_50HZ   0xC0
#define LIS3DSH_CTRL5_ST_POS    0x02 /* ST2:ST1 = 01: positive self-test */
#define LIS3DSH_CTRL6_ADD_INC   0x10
#define LIS3DSH_CTRL6_FIFO_EN   0x40
#define LIS3DSH_FIFO_BYPASS     0x00
#define LIS3DSH_FIFO_STREAM     0x40 /* FMODE = 010: when full, newest sample overwrites oldest */
#define LIS3DSH_FIFO_SRC_OVRN   0x40
#define LIS3DSH_FIFO_SRC_FSS    0x1F
#define LIS3DSH_FIFO_DEPTH      32
#define LIS3DSH_STATUS_ZYXDA    0x08

/* LIS3DSH_Check results */
#define LIS3DSH_CHECK_OK        0
#define LIS3DSH_CHECK_I2C      -1 /* no ACK / read error */
#define LIS3DSH_CHECK_ID       -2 /* WHO_AM_I mismatch */
#define LIS3DSH_CHECK_CONFIG   -3 /* CTRL_REG4 differs from configured value (chip was reset) */

typedef struct {
    int     whoAmI;  /* -1 if unread */
    int     ctrl4;   /* -1 if unread */
    int16_t raw[3];  /* LSB, used to detect stuck data */
    int16_t mg[3];
} Lis3dshCheck_t;

/* Driver API */
int LIS3DSH_Init(void);
/** Quick check (WHO_AM_I, CTRL_REG4, 1 XYZ sample); @return LIS3DSH_CHECK_x */
int LIS3DSH_Check(Lis3dshCheck_t *out);
/** @return 7-bit I2C address found, 0 if none yet */
uint8_t LIS3DSH_GetAddr(void);
/** Last self-test result (0 pass, 1 out of range, -1 error, -2 not run) */
int LIS3DSH_GetLastSelfTest(int16_t deltaMg[3]);
/** Power down the sensor: soft reset to power-down (ODR = 0, SM / interrupts off); @return 0 on success */
int LIS3DSH_PowerDown(void);
int LIS3DSH_IsReady(void);
int LIS3DSH_ReadXYZ(int16_t mg[3]);
int LIS3DSH_ReadAvgXYZ(int32_t mg[3], int *count);
int LIS3DSH_SelfTest(int16_t deltaMg[3]);
/* Motion detection mode (LIS3DSH_MotionArm) */
#define LIS3DSH_MOTION_NONE     0
#define LIS3DSH_MOTION_ABS      1 /* SM1: |a| > largest axis + delta (only the gravity-bearing axis is sensitive) */
#define LIS3DSH_MOTION_DELTA    2 /* SM2 + constant shift: |a - g| > delta on all 3 axes */

/** Arm motion detection; @return 0 on success. thrMg = armed threshold (mg) */
int LIS3DSH_MotionArm(int deltaMg, int *thrMg);
int LIS3DSH_MotionDisarm(void);
/** Read OUTS to clear the latched interrupt; @return OUTS (axes over threshold), -1 on error */
int LIS3DSH_MotionClear(void);
/** Mode of the last successful arm (LIS3DSH_MOTION_x, kept after disarm) */
int LIS3DSH_MotionLastMode(void);
/** Average of n new samples (FIFO off, readable while SM is running); @return 0 on success */
int LIS3DSH_ReadGravity(int32_t mg[3], int n);

#endif /* _DRV_LIS3DSH_H_ */
