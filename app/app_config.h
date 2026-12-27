#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include "hal/hal_os.h"

/* ---- Default reporting intervals (Config cmd 4) ---- */
#define TRACKING_PERIOD_MOVING_DEFAULT 10   // 10 seconds while the vehicle is moving
#define TRACKING_PERIOD_STOPPED_DEFAULT 300 // 300 seconds while the vehicle is stopped/parked
#define TRACKING_PERIOD_MIN_SEC 5    // Minimum time between reports
#define TRACKING_PERIOD_MAX_SEC 3600 // Maximum time between reports

/* Interval for sending parked-stop frame 6 (seconds) — Config cmd 26 */
#define PARK_REPORT_PERIOD_SEC_DEFAULT 60
#define PARK_REPORT_PERIOD_SEC_MAX 900

/* Frame 5 — driver work time */
#define WORK_PERIODIC_SEC 60
#define WORK_LOGOUT_STOP_SEC 900   /* stopped >= 15 minutes → logout (5-3) */
#define WORK_LXLT_LIMIT_MIN 240    /* LXLT (continuous driving) over 4 hours */
#define NASA_DEFAULT_DRIVER_NAME    "HO VA TEN LAI XE"
#define NASA_DEFAULT_DRIVER_LICENSE "GIAYPHEPXE"

/* Speed threshold to distinguish moving/stopped (km/h) — Config cmd 10 */
#define TRACKING_SPEED_THRESHOLD_DEFAULT 3

/* GPS speed unit conversion factor (knots) to km/h */
#define KNOTS_TO_KMH 1.852

#define ERROR_RETRY_DELAY_SEC 30 // Retry delay when a report fails
#define APP_STARTUP_DELAY_SEC 5  // Delay after startup
#define TASK_BASE_SLEEP_TICKS (HAL_TICKS_PER_SEC) // Base tick count

/* Login ACK timeout */
#define NASA_LOGIN_ACK_TIMEOUT_SEC 30 // ACK wait time at login

/* NTP / GNSS */
#define NASA_NTP_SERVER "pool.ntp.org"
#define NASA_NTP_TIMEZONE_PARAM 28
#define NASA_GNSS_UTC_OFFSET_HOURS 7
/* If the RTC drifts by more than this many seconds from GNSS time / Server time (login ACK),
 * rewrite it. Previously it was written only when the RTC had no time: if the modem set it
 * incorrectly (log 18/11: +1 hour after power loss) it stayed wrong */
#define RTC_MAX_DRIFT_SEC 60
/* Reset daily counters (daily km, msgId...) from the RTC in every state, without waiting
 * for login. After boot, trust the RTC date only once GNSS time / Server time is available,
 * or after this many seconds of uptime (must still roll the day with neither network nor GNSS) */
#define DAY_RTC_TRUST_UPTIME_SEC 600
#define NASA_GNSS_TIME_MAX_AGE_SEC 120
#define NASA_NTP_MSGQ_WAIT_MS 120000u
#define NASA_NTP_RETRY_INTERVAL (200 * 30)
#define NASA_NTP_MAX_ATTEMPTS 3
#define NASA_NITZ_ENABLE_VALUE 1
#define NASA_SERVER_CMD_BUF_SIZE 1024

/* SIM insert / remove without URC (app_sim.c) */
#define SIM_POLL_SEC 5                 // SIM status poll interval
#define SIM_ABSENT_CONFIRM 2           // Consecutive not-ready polls before treating as SIM removed
#define SIM_REDETECT_AFTER_SEC 30      // How long after SIM loss before starting radio off / on
#define SIM_REDETECT_INTERVAL_SEC 60   // Radio off / on interval while the SIM is still missing
#define SIM_RADIO_OFF_SEC 3            // Radio-off duration each cycle
#define SIM_RADIO_ON_RETRY 3           // Consecutive CFUN=1 attempts (1 s apart); if still failing, retry every SIM_POLL_SEC
#define SIM_ICCID_CHECK_SEC 60         // ICCID compare interval to detect a quick SIM swap
#define NASA_SERVER_RECV_TIMEOUT_US 0

#define PARK_STOP_CONFIRM_SEC 3 // Parked-stop confirmation time
#define ACC_DEBOUNCE_CYCLES 6   // ACC debounce cycle count

/* Heading thresholds — send more often when turning */
#define HEADING_THRESHOLD_SHARP_DEG 30.0 // Sharp-turn angle
#define HEADING_THRESHOLD_TURN_DEG 15.0  // Turn angle
#define HEADING_PERIOD_SHARP_SEC 2       // Reduce interval on a sharp turn
#define HEADING_PERIOD_TURN_FACTOR 0.5   // Reduce interval on a turn
#define HEADING_MIN_SPEED_KPH 3.0 // Minimum speed to detect heading change (was 8: missed slow turns at intersections)
/* Confirm a turn from LIS3DSH lateral acceleration (app_nasa.c TurnPoll): shorten
 * the send interval as soon as the vehicle starts turning, without waiting for GPS heading to change by 15° / 30°.
 * Lateral acceleration = v x yaw rate: 40 km/h turning 6°/s ~ 120 mg, 12°/s ~ 250 mg. */
#define ACCEL_TURN_ENABLE 1
#define ACCEL_TURN_MG 120             // >= this threshold: turn -> moving interval x HEADING_PERIOD_TURN_FACTOR
#define ACCEL_TURN_SHARP_MG 250       // >= this threshold: sharp turn -> HEADING_PERIOD_SHARP_SEC
#define ACCEL_TURN_CONFIRM_SEC 2      // higher level must hold this many seconds (1 s loop) before accepting
#define ACCEL_TURN_RELEASE_SEC 2      // after the turn ends, hold this many seconds before restoring the normal interval
#define ACCEL_TURN_GRAVITY_TAU_SEC 60 // gravity filter time constant while moving (seconds)

/* Odometer */
#define ODOM_MIN_DIST_KM 0.001       // Minimum distance to count toward the odometer
#define ODOM_MAX_JUMP_FACTOR 3.0     // Maximum odometer jump factor
#define ODOM_MAX_STATIONARY_KM 0.100 // Maximum distance while stopped/parked
#define ODOM_GPS_LOSS_TIMEOUT_SEC 30 // GPS-loss time before resetting the odometer
#define ODOM_JUMP_MIN_CALC_SPEED_KPH 30.0 // Minimum floor speed used to compute maxDist for the jump filter
/* Save daily km (with position) while moving. Previously 60 s / 50 m: a reboot
 * mid-route could lose up to 60 s of km and resend an old distant position (jump backward) */
#define ODOM_SAVE_INTERVAL_SEC 10     // Minimum interval between daily-km saves while moving
#define ODOM_SAVE_MIN_DELTA_KM 0.02  // Save only when daily km changes by at least 20 m (when stopped: save every change)
#define ODOM_RESTORE_MAX_KM 5000.0   // Reloaded daily km above this is treated as corrupt
/* After reboot: add the distance from the position saved with km to the first fix if the last
 * save is <= ODOM_BOOT_BRIDGE_MAX_SEC ago (by RTC) and average speed
 * does not exceed ODOM_BOOT_BRIDGE_MAX_KPH */
#define ODOM_BOOT_BRIDGE_MAX_SEC 600
#define ODOM_BOOT_BRIDGE_MAX_KPH 130

#define MOVING_CONFIRM_SEC 3   // Moving-state confirmation time
#define STOPPED_CONFIRM_SEC 10 // Stopped-state confirmation time (matches Park)
#define PARKED_CONFIRM_SEC 600 // Continuous stop (10 minutes = 600s) to confirm Parked (accMode 0 or fallback)
#define PARK_FRAME_GUARD_SEC 5 // Minimum time (5s) to delay sending frame 6-3 after sending 6-1

/* Minimum real displacement from the anchor point to confirm the vehicle is moving (reject GPS
 * noise while parked — urban noise can report speeds up to 26 km/h while the position only
 * wanders around the parking point) */
#define MOVING_MIN_DISPLACEMENT_KM 0.015 // 15 m
/* Reject speed noise when ACC is on but the vehicle is stationary (stopped but not yet parked: red light,
 * idling, accMode 0). Previously GPS speed > threshold (command 10)
 * for MOVING_CONFIRM_SEC seconds was enough to report moving. Now also (app_gps.c FilterMovingStatus):
 *  - must leave the anchor (average position while stopped) by >= MOVING_ACC_ON_MIN_DISPLACEMENT_KM
 *    over MOVING_DISP_CONFIRM_SAMPLES consecutive samples. 0 = off, speed-only as before;
 *  - samples with HDOP > MOVING_START_MAX_HDOP or fewer than 5 satellites are not counted as
 *    "over threshold" while the vehicle is stopped / parked (does not affect a vehicle already moving). 0 = off.
 * Distance from the anchor until moving is confirmed is still added to km (UpdateOdometer). */
#define MOVING_ACC_ON_MIN_DISPLACEMENT_KM 0.020 // 20 m
#define MOVING_DISP_CONFIRM_SAMPLES 2
#define MOVING_START_MAX_HDOP 4.0
/* Satellite mode (command 3) — domestic Unicorecomm chip; the SDK only has 3 modes */
#define GNSS_MODE_MIN 1
#define GNSS_MODE_MAX 3
#define GNSS_MODE_DEFAULT 1 // 1 = GPS + BeiDou + QZSS (most satellites)

/* GNSS chip static-hold mode ($CFGDYN): below the speed threshold the chip holds
 * position, preventing drift while stopped. 100 cm/s = 3.6 km/h, matching the 3 km/h moving/stopped threshold. 0 = off */
#define GNSS_STATIC_HOLD_CMS 100

/* AGPS (faster satellite acquisition). Manufacturer recommends <= 12 times/day; calling more often can hang */
#define AGPS_ENABLE 1
#define AGPS_NO_FIX_WAIT_SEC 60      // Network up but no fix after this many seconds (from power-on) then download AGPS
#define AGPS_MIN_INTERVAL_SEC 7200   // Minimum 2 hours between downloads

/* Position when GPS is lost. A fix older than GPS_FIX_STALE_SEC (GNSS silent / powered off during
 * sleep) is no longer treated as valid: send the held position, speed 0, satellite count 0. */
#define GPS_FIX_STALE_SEC 5
/* Last valid position is saved to NASA_POS_FILE so a reboot does not send 0,0.
 * Written only after moving >= POS_SAVE_MIN_KM, and when the vehicle is stopped or
 * POS_SAVE_INTERVAL_SEC has elapsed while moving (reduce flash writes). */
#define POS_SAVE_MIN_KM 0.03
#define POS_SAVE_INTERVAL_SEC 300

/* LBS (cell-tower position, AT+CLBS / sAPI_LocGet) when GPS is lost. Query only
 * while a Server session is active, fix lost >= LBS_NO_FIX_WAIT_SEC, and: no position
 * yet, or the vehicle is moving / ACC on (may have moved far from the held position). Accuracy
 * is a few hundred meters: do not add to the odometer, do not change moving / stopped state. */
#define LBS_ENABLE 1
#define LBS_NO_FIX_WAIT_SEC 60       // Query LBS only after this many seconds without a fix
#define LBS_INTERVAL_SEC 300         // Interval between queries when the previous one succeeded
#define LBS_RETRY_SEC 120            // Interval between queries when the previous one failed
#define LBS_TIMEOUT_SEC 30           // Maximum wait for a result (documentation: 9 s)
#define LBS_MAX_ACC_M 3000           // Discard results less accurate than this
#define LBS_MAX_PER_DAY 120          // Maximum queries in 24 hours of device runtime

/* Hardware watchdog (simcom_wtd.h): gpio_status task feeds every 0.5 s; enabled only after
 * NASA_Init finishes (backup flash scan at boot can take a while) */
#define HW_WDT_ENABLE 1
#define HW_WDT_PERIOD_REG 0x04       // Hardware watchdog period: 0x04 = 16 seconds (per SDK demo)
#define GNSS_NO_URC_RESTART_SEC 60   // No GNSS URC for this many seconds then power GNSS off / on
#define GNSS_TASK_HANG_SEC 120       // gnss_task ran no loop for this many seconds = hung -> stop feeding the watchdog

/* Silent Server: no bytes received from the Server for this many seconds then disconnect and
 * reconnect (the Server only returns the login ACK; a half-open TCP connection can still send into
 * the buffer so it does not report an error). 0 = off */
#define SERVER_SILENT_RECONNECT_SEC 0

/* Deep sleep to save vehicle battery (app_nasa.c, SleepPoll / SleepDeepStep): ACC off and vehicle
 * stationary continuously past the wait time then send a last frame, disconnect Server, turn radio off
 * (CFUN=4), turn GNSS off, turn LEDs off, stop all tasks, and put the module into sleep
 * (sAPI_SystemSleepSet). While sleeping only nasa_reporter wakes every SLEEP_POLL_SEC seconds
 * to read the ACC pin, accelerometer interrupt, and feed the watchdog; other tasks wait
 * SLEEP_IDLE_TASK_SEC seconds / cycle or until woken. Only ACC on or
 * vibration (LIS3DSH) fully wakes; SMS / Server commands cannot arrive because the radio is off, except
 * during a periodic wake. Sleep only when the ACC wire is trusted (accMode 1, or 2 and the wire has
 * previously reported ON). Enable / disable, wait time, and periodic wake interval are set by command 42. */
#define SLEEP_ENABLE_DEFAULT 1
#define SLEEP_DELAY_SEC_DEFAULT 1800       // ACC off + stationary 30 minutes then sleep
#define SLEEP_DELAY_SEC_MIN 60
#define SLEEP_DELAY_SEC_MAX 86400
/* Periodic wake while sleeping (SleepPoll): each cycle turn radio + GNSS on, connect, log
 * in, send 1 position frame (replay black-box points if any) then sleep again immediately; if
 * connection fails within SLEEP_PERIODIC_AWAKE_MAX_SEC, store the position as a black-box point and
 * sleep again. If ACC turns on / vehicle moves / a command arrives during a periodic wake, stay fully awake.
 * The period is counted from entering sleep. 0 = off (no periodic frames).
 * Stored under key slpp (old key slpw = 3600 while unused; ignore it so the new default applies). */
#define SLEEP_WAKE_PERIOD_SEC_DEFAULT (6 * 3600)
#define SLEEP_WAKE_PERIOD_SEC_MIN 300
#define SLEEP_WAKE_PERIOD_SEC_MAX 86400
#define SLEEP_PERIODIC_AWAKE_MAX_SEC 180   // Periodic wake lasts at most this many seconds (wait for network + login + send)
#define SLEEP_EVENT_HOLD_SEC 120           // Wake from vibration / false ACC interrupt: stay awake at least this many seconds before sleeping again
#define SLEEP_POLL_SEC 8                   // While sleeping: nasa_reporter wakes every 8 s to read ACC / sensor and feed the hardware watchdog (16 s)
#define SLEEP_IDLE_TASK_SEC 60             // While sleeping: gpio_status, gnss_task, SmsRecvTask, agps, ntp wait this many seconds / cycle (wake early if signaled)
#define SLEEP_ACC_CONFIRM_TICKS 20         // ACC pin at on level: re-read after 100 ms to confirm, then wake
#define SLEEP_STATUS_LOG_SEC 600           // While sleeping: log sleep / USB / voltage flags every this many seconds (for current-draw checks). 0 = off
/* Weak battery (measured with ACC off, while awake): below the threshold SLEEP_LOW_BATT_CONFIRM
 * consecutive times then sleep after SLEEP_LOW_BATT_DELAY_SEC instead of waiting the full configured
 * time. Cleared when voltage rises above threshold + 0.3 V. 0 = off. Threshold is for 12 V vehicles; 24 V
 * vehicles never reach it. */
#define SLEEP_LOW_BATT_VOLT 11.0f
#define SLEEP_LOW_BATT_HYST_VOLT 0.3f
#define SLEEP_LOW_BATT_CONFIRM 3
#define SLEEP_LOW_BATT_DELAY_SEC 60

/* GNSS / AGPS debug log: time to fix, fix lost / regained, reason AGPS was not downloaded,
 * periodic status ([GNSS/Stat]). 0 = disable for release if the log is too noisy */
#define GNSS_DEBUG 1
#define GNSS_DEBUG_STATUS_SEC 30     // Interval for printing [GNSS/Stat] and AGPS skip reasons

/* Stationary anchor = average of good GPS samples (app_gps.c ApplyStationaryAnchor) */
#define ANCHOR_MAX_HDOP 2.5                // Samples with larger HDOP are not merged into the anchor
#define ANCHOR_OUTLIER_KM 0.025            // Samples more than 25 m from the average are dropped (multipath noise)
#define ANCHOR_MIN_SAMPLES_FOR_REJECT 10   // Do not reject far samples until this many samples exist
#define ANCHOR_RESTART_REJECTS 30          // 30 consecutive good samples rejected then rebuild the anchor
#define ANCHOR_MAX_SAMPLES 900            // After 15 minutes of samples (1 sample/second) keep the anchor fixed

/* ACC off and the vehicle is moved farther from the anchor than this (tow / carry) then leave parked */
#define PARKED_ACC_OFF_MIN_DISPLACEMENT_KM 0.150 // 150 m

/*
 * accMode rules (Config cmd 8):
 *  - accMode == 0 (GPS Speed only): Parked after continuous stop >= PARKED_CONFIRM_SEC (600s).
 *  - accMode == 1 (Wire ACC only + Fallback): ACC OFF -> COASTING_TO_PARK -> PARKED when speed <= thresh. Fallback 600s.
 *  - accMode == 2 (Hybrid ACC): same as accMode 1 if the ACC wire has reported ON since boot;
 *    if not (vehicle has no ACC wire) then follow speed as in accMode 0.
 *  - ACC pin never read yet: do not treat as ACC OFF, follow speed.
 */

/* Device version RV26 / A7677S */
#define NASA_DEVICE_NAME "RV4G"
#define NASA_HW_CODE "v1.0"
#define NASA_FW_CODE "v1.11.261123"
#define NASA_SERVER_HOST_DEFAULT "103.57.209.16"
#define NASA_SERVER_PORT_DEFAULT 2590
#define NASA_PDP_ID 1

/* FOTA — firmware update from URL (Config cmd 33): filename customer_app.bin
 * → application update; any other name (e.g. system_patch.bin) → system update */
#define FOTA_APP_FILE_NAME "customer_app.bin"
/* System FOTA: timeout if there is no progress. Must be long enough: after receiving
 * the first ~64 KB, the SDK pauses reception to check the old firmware (several minutes, no
 * callback) then continues downloading. */
#define FOTA_SYS_STALL_SEC 1200
#define FOTA_URL_MAX_LEN 200       // Maximum URL length (including scheme)
#define FOTA_START_DELAY_SEC 3     // Wait until the command reply is sent before starting the download
#define FOTA_MAX_ATTEMPTS 3        // Download retry count on error
#define FOTA_RETRY_DELAY_SEC 10    // Wait time between retries
#define FOTA_RECV_TIMEOUT_MS 5000  // Timeout waiting for server data
#define FOTA_ERR_CRC (-100)        // Download finished but package CRC is wrong
#define FOTA_ERR_SYS_FAIL (-101)   // System FOTA: SDK reported download/verify failure
#define FOTA_ERR_SYS_TIMEOUT (-102) // System FOTA: no progress

/* Battery voltage: weak-battery threshold (Volt) */
#define NASA_BATTERY_LOW_VOLT 10.5f

/* Supply voltage measurement (NASA_GetVoltage): VIN through divider R2 220k / R3 10k (actual
 * board; schematic says 7.5k but it was verified as 10k), BAT54S clamp to VDD_1V8,
 * into module ADC2. ADC measures up to ~1.2 V -> max 1200 mV x 23 = 27.6 V:
 * a 24 V vehicle with engine running (charging 27.6..28.8 V) will hit the ceiling (report ">=27.6V").
 * UART log 18/11: ADC2 stable 556..560 mV at 12.1 V supply (x23 = 12.8 V);
 * ADC1 floating (619 -> 1198 mV). Calibration: factor = meter V / (adc2 mV / 1000),
 * inspect raw mV with SMS sa,42. */
/* VOLT_ADC_CHANNEL (ADC channel connected to ADC_VIN): board_pins.h */
#define VOLT_DIVIDER_RATIO 23.0f       // (R2 + R3) / R3 = (220k + 10k) / 10k
#define VOLT_ADC_FULL_SCALE_MV 1200u   // ADC saturates at this level
#define VOLT_ADC_SAT_MARGIN_MV 5u      // >= full scale - margin is treated as saturated
#define VOLT_ADC_SAMPLES 8             // average this many samples per measurement
#define VOLT_FALLBACK_VOLT 12.0f       // every sample read failed (0 mV): use this value
#define NASA_SPEED_LIMIT_KPH    120 

/* Config lock / central phone number — 0 = off (unused) */
#define NASA_LOCK_FEATURE_ENABLE 0
#define NASA_LOCK_AFTER_DAYS 10

/* Configuration over the USB virtual COM port (app_com.c): type na,... / sa,... on the AT port.
 * When enabled the firmware receives AT-port data; lines starting with "AT..." are forwarded to the module. 0 = off */
#define COM_CFG_ENABLE 1
#define COM_ECHO 1                     // echo typed characters (terminal does not echo itself)

/* Files storing config / backup on the internal FS */
#define NASA_CFG_FILE "C:/rv26.cfg"
#define NASA_BACKUP_FILE "C:/rv26_bak.dat"
#define NASA_ODOM_FILE "C:/rv26_odo.dat" /* daily km, reloaded after boot */
#define NASA_POS_FILE "C:/rv26_pos.dat"  /* last valid position, reloaded after boot */
#define NASA_RST_FILE "C:/rv26_rst.dat"  /* self-reset cause (NASA_SysReset), read and deleted at boot */

/* Self-reset cause, written to NASA_RST_FILE before reset; the next boot
 * puts it in the login frame as R-<primary>.<code>. Range 60..69 does not collide with
 * PMIC codes (R-x.<on><off>, tens digit <= 5). R-3.x with no code below
 * (e.g. R-3.38) = SDK reset itself outside these paths. */
#define RST_CAUSE_CMD_RESET     60  // command "reset" / "reset#" (SMS, TCP)
#define RST_CAUSE_CMD9          61  // command 9
#define RST_CAUSE_SCHEDULE      62  // scheduled reset command 32
#define RST_CAUSE_NET_DISCONN   63  // Server disconnect > NET_DISCONN_RESET_SEC
#define RST_CAUSE_FOTA          64  // FOTA download finished
#define RST_CAUSE_SWWDT         65  // nasa_reporter not running > 180 s (awake)
#define RST_CAUSE_SWWDT_SLEEP   66  // nasa_reporter not running > 180 s (sleeping)
#define RST_CAUSE_GNSS_HANG     67  // gnss_task hung -> stop feeding the hardware watchdog
#define RST_CAUSE_ABORT         68  // abort(): crash / assert in SDK / C library
/* Scheduled reset command 32: must run at least this many seconds from power-on (avoid repeated
 * reset when boot finishes still inside minute 0 of the scheduled hour) */
#define SCHEDULE_RESET_MIN_UPTIME_SEC 3600
#define NASA_BACKUP_INTERVAL_SEC 10
#define NASA_BACKUP_MAX_RECORDS 2000
#define NASA_BACKUP_REPLAY_BURST 5 

/* Module GPIO pins, SPI / I2C / ADC channels: port/<chip>/board_pins.h */
#include "board_pins.h"

/*
 * LIS3DSH accelerometer over I2C (drv_lis3dsh.c). CS tied to Vdd_IO (select I2C);
 * the driver probes address 0x1E (SEL = GND, RV26 board) then 0x1D (SEL = Vdd). Vdd_IO must match
 * the module I/O level (1.8 V); SCL/SDA pull-ups to Vdd_IO.
 *  - Channel 0 = CI2C (pin37 SDA / pin38 SCL on the A767x family) — confirmed on the board
 *  - No sensor / error: firmware continues as before
 */
/* LIS3DSH_I2C_CHANNEL: board_pins.h */
#ifndef LIS3DSH_ODR
#define LIS3DSH_ODR LIS3DSH_ODR_25HZ // ~ a few tens of µA; enough for vibration / motion detection
#endif
#define ACCEL_LOG_SEC 10 // While awake: log X/Y/Z (mg) every this many seconds to check mounting. 0 = off
/* LIS3DSH health check while awake (app_nasa.c AccelHealthPoll, inspect with sa,43):
 * WHO_AM_I, CTRL_REG4 still correct (lost = chip reset from a voltage dip), data not
 * stuck, |g| reasonable. Error -> re-init; sensor missing -> retry periodically. */
#define ACCEL_HEALTH_SEC 30   // check interval (seconds). 0 = off
#define ACCEL_REINIT_SEC 300  // no sensor: retry init every this many seconds
#define ACCEL_FAIL_MAX 3      // consecutive I2C errors / wrong WHO_AM_I then treat as failed
#define ACCEL_STUCK_MAX 10    // consecutive identical raw X/Y/Z then treat as stuck data
#define ACCEL_G_MIN_MG 400    // |g| outside [MIN, MAX] for ACCEL_BAD_G_MAX consecutive times -> error
#define ACCEL_G_MAX_MG 1800
#define ACCEL_BAD_G_MAX 5
/* While sleeping: wake on vibration / movement. On entering sleep, arm SM1 with threshold = largest
 * axis while stationary + MOTION_WAKE_DELTA_MG; INT1 stays latched until SleepPoll reads
 * OUTS1 (each sleep loop is 5 s so a short vibration counts as 1 interrupt). After
 * MOTION_WAKE_EVENTS interrupts within MOTION_WAKE_WINDOW_SEC seconds, fully wake —
 * a door slam / another vehicle passing is only 1 interrupt; being towed / carried vibrates continuously. */
/* The three values below are defaults, adjustable with command 43 (saved in config) */
#define MOTION_WAKE_DELTA_MG 150
#define MOTION_WAKE_DELTA_MG_MIN 30        // below this, sensor noise + background vibration easily false-trigger
#define MOTION_WAKE_DELTA_MG_MAX 900       // max threshold 127 LSB x 15.6 mg ~ 1980 mg including gravity
#define MOTION_WAKE_EVENTS 3
#define MOTION_WAKE_EVENTS_MIN 1
#define MOTION_WAKE_EVENTS_MAX 20
#define MOTION_WAKE_WINDOW_SEC 60
#define MOTION_WAKE_WINDOW_SEC_MIN 10
#define MOTION_WAKE_WINDOW_SEC_MAX 600
/* Tilt while sleeping: every SLEEP_POLL_SEC read the gravity vector; if it differs from the
 * sleep-entry vector by more than this many degrees (still different after a 1 s re-read) then wake — catches a vehicle being lifted / towed
 * smoothly without enough vibration. 0 = off. Follows vibration-wake enable / disable (command 43) */
#define MOTION_TILT_DEG 8
#define MOTION_TILT_SAMPLES 4              // average sample count per read (25 Hz: 160 ms)
/* Vehicle moving with ACC off (pushed / towed / carried): ACC wire off (accMode 1, or 2
 * after the wire has been seen on) and GPS speed (real fix) > command 10 threshold continuously
 * for NOACC_MOVE_CONFIRM_SEC seconds and has left the parking spot by >= NOACC_MOVE_MIN_DIST_M meters
 * (if no parking spot yet, wait 3x as long). Then: send !NASA,2 immediately, send interval as
 * while moving, do not sleep; warning SMS to owner numbers 1, 2 (commands 17, 18). Ends when
 * stationary for NOACC_MOVE_END_SEC seconds or ACC turns on */
#define NOACC_MOVE_ENABLE 1
#define NOACC_MOVE_CONFIRM_SEC 10
#define NOACC_MOVE_MIN_DIST_M 50
#define NOACC_MOVE_END_SEC 300
#define NOACC_MOVE_SMS_ENABLE 1
#define NOACC_MOVE_SMS_MIN_SEC 1800        // minimum interval between warning SMS (vehicle towed stop / go multiple times)

/* Device status bitmask (RV26 protocol — frames 2/7) */
#define ST_GPS (1u << 0)
#define ST_FLASH_OK (1u << 1)
#define ST_ACC (1u << 2)
#define ST_DOOR (1u << 3)
#define ST_AC (1u << 4)
#define ST_DRIVER (1u << 5)
#define ST_SPEED_VIOLATION (1u << 6)
#define ST_LXLT_VIOLATION (1u << 7)
#define ST_BATTERY_OK (1u << 8)
#define ST_FUEL_RS232 (1u << 9)
#define ST_FUEL_PULSE (1u << 10)
#define ST_TEMP_SENSOR (1u << 11)
#define ST_SOS (1u << 12)
#define ST_BEN (1u << 13)

#endif /* APP_CONFIG_H */
