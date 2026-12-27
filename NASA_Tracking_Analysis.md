# NASA Tracking program structure analysis (SIMCom A7677S)

This document describes in detail the structure of the journey-monitoring firmware that runs on the SIMCom **A7677S** 4G module (ASR1606, OpenSDK V702): layers, tasks, connection state machine, GPS processing flow, business rules, blind-spot buffer, and control commands. A shorter overview is in [README.md](README.md); the HAL layer has its own document at [hal/README.md](hal/README.md).

| Item | Value | Where |
|---|---|---|
| Device name | `RV4G` | `NASA_DEVICE_NAME`, [app_config.h](app/app_config.h) |
| Firmware version | `v1.11.261123` (sent in the login message, `sa,33`) | `NASA_FW_CODE`, [app_config.h](app/app_config.h) |
| Boot log line | `NASA_TRACKING v1.11.261123` | [app_main.c](app/app_main.c), prints `NASA_FW_CODE` |
| Hardware | `v1.0` | `NASA_HW_CODE` |
| Default server | `103.57.209.16:2590` | `NASA_SERVER_HOST_DEFAULT`, `NASA_SERVER_PORT_DEFAULT` |
| Build variant | `A7677S_MANV_1606_V702_OPENSDK` | `.\GNUmake.exe A7677S_MANV_1606_V702_OPENSDK` (run in cmd/PowerShell) |
| SDK | SIMCom OpenSDK 11/2024 package; MANV kernel / `sc_lib` from 07/2024 (unchanged in the new package) | Section 18, [README.md](README.md) section 15 |

---

## 1. Layers

Application code does not call the SIMCom SDK directly. Every hardware, network, and OS access goes through `HAL_*` functions; only the `port_*.c` files in [port/simcom_a7677s/](port/simcom_a7677s/) include SDK headers (via `port_sdk.h`); the list of SDK functions currently used is in [SDK_API_LIST.md](port/simcom_a7677s/SDK_API_LIST.md). Upgrading or changing the SDK therefore only requires editing `port/`.

```text
┌────────────────────────────────────────────────────────────────────┐
│ APPLICATION  app/: app_main.c, app_*.c, drv_*.c                    │
│              (business logic, !NASA protocol, commands, buffer)    │
├────────────────────────────────────────────────────────────────────┤
│ HAL          hal/hal_os.h  hal_net.h  hal_gnss.h  hal_gpio.h        │
│              hal_adc.h  hal_spi.h  hal_fs.h  hal_sms.h  hal_fota.h  │
│              hal_log.h                                              │
├────────────────────────────────────────────────────────────────────┤
│ PORT         port/simcom_a7677s/: port_entry.c (SDK entry),        │
│              port_*.c → calls SDK sAPI_*, board_pins.h             │
├────────────────────────────────────────────────────────────────────┤
│ KERNEL       SIMCom OpenSDK (kernel/, sc_lib/) — domestic          │
│              Unicorecomm GNSS chip (SC_DRIVER_GNSS_UNIC)           │
└────────────────────────────────────────────────────────────────────┘
```

---

## 2. Directory tree and file roles

```text
NASA-TRACKING-A7677S/
├── app/                    Application code (calls only hal/*.h); app_sources.cmake lists sources
│   ├── app_main.c / .h         APP_Main(): init, create nasa_reporter and SmsRecvTask; abort()
│   ├── app_config.h            All constants: periods, thresholds, GPIO pins, GNSS, AGPS, FOTA, version
│   │
│   ├── app_nasa.c / .h         Connection & reporting state machine, pack !NASA messages, software watchdog
│   ├── app_network.c / .h      PDP, TCP socket to Server, assemble received lines and classify (!NASA / command)
│   ├── app_gps.c / .h          Parse GNSS URCs, moving/stopped filter, stationary anchor, odometer, AGPS, debug log
│   ├── app_park_rules.c / .h   Park/stop rules → !NASA,6 messages (pure C)
│   ├── app_lxlt_rules.c / .h   Driving-session / continuous-driving rules → !NASA,5 messages (pure C)
│   ├── app_cmd.c / .h          Parse & execute na,<code>,... / sa,<code> from SMS or Server
│   ├── app_sms.c / .h          Configure SMS modem, extract sender + content, hand to app_cmd, reply by SMS
│   ├── app_cfg.c / .h          Device configuration: flash (sector 0/1) + file C:/rv26.cfg
│   ├── app_backup.c / .h       Blind-spot buffer: record ring on external flash, fallback file C:/rv26_bak.dat
│   ├── app_fota.c / .h         Firmware update from URL (command 33), fota_task
│   ├── app_sim.c / .h          Detect SIM remove / insert / swap by periodic polling
│   ├── app_indication.c / .h   gpio_status task: ACC debounce, LEDs, DOUT, watchdog supervision
│   ├── app_utils.c / .h        Ticks, datetime formatting, ntp_sync task
│   ├── app_com.c / .h          Configuration over the USB virtual COM port
│   ├── drv_en25qh64a.c / .h    8 MB SPI flash driver (W25Q64JV / EN25QH64A), auto-probes SPI channel
│   ├── drv_lis3dsh.c / .h      LIS3DSH accelerometer driver (I2C)
│   └── app_sources.cmake       Source + include list, INCLUDEd by the root CMakeLists.txt
│
├── hal/                    HAL interface (*.h) + README
│
├── port/simcom_a7677s/     SIMCom SDK-dependent part
│   ├── port_entry.c        SDK entry: userSpaceEntry, userSpace_Main() → ApiMapInit() → APP_Main()
│   ├── port_sdk.h          Collects SDK headers (only port_*.c include this)
│   ├── port_log.c          HAL_LOG, HAL_USBCOM (usb_log task)
│   ├── port_os.c           HAL_OS: tasks, mutex, queues, ticks, sleep, watchdog
│   ├── port_periph.c       HAL_GPIO, HAL_SPI, HAL_I2C, HAL_ADC
│   ├── port_net.c          HAL_NET: PDP, TCP socket, radio, SIM, IMEI
│   ├── port_gnss.c         HAL_GNSS: gnss_task and agps_task, RTC, LBS
│   ├── port_sms.c          HAL_SMS
│   ├── port_fs_fota.c      HAL_FS, HAL_FOTA
│   ├── board_pins.h        GPIO pads, SPI / I2C / ADC channels of the RV26 board
│   └── SDK_API_LIST.md     SDK functions / types in use, for comparison when upgrading the SDK
│
├── kernel/, sc_lib/        SDK: kernel + libraries per module variant (uses A7677S_MANV_1606_V702_OPENSDK)
├── config/, tools/         SDK: build config, link script, toolchain, packaging tools
├── CMakeLists.txt, Makefile, makeDepend.mak   SDK, edited only at the spots listed in README section 15
├── sc_demo/, sc_lib_v2/, examples/, ...       SDK: demos / samples, not built into firmware
│
└── out/A7677S_MANV_1606_V702_OPENSDK/   Build output: customer_app.bin (FOTA), burn.zip (cable flash); not committed
```

---

## 3. Startup

`userSpace_Main()` ([port_entry.c](port/simcom_a7677s/port_entry.c)) calls `ApiMapInit()` then `APP_Main()` ([app_main.c](app/app_main.c)); it runs once in this order:

| Step | Function | Work |
|---|---|---|
| 1 | `ApiMapInit()` | Load the SDK function table ([port_entry.c](port/simcom_a7677s/port_entry.c)) |
| 2 | `HAL_OS_TaskSleep(5 s)` | Wait for the modem to settle (`APP_STARTUP_DELAY_SEC`) |
| 3 | `EN25_Init()` | Probe external flash on the SPI channels, read chip ID |
| 4 | `CFG_Init()` | Load configuration: flash sector 0 → sector 1 → file `C:/rv26.cfg` → defaults |
| 5 | `LIS3DSH_Init()` + `LIS3DSH_SelfTest()` | Init accelerometer and self-test; if `na,43,off` was saved, `LIS3DSH_PowerDown()`; skip if no sensor |
| 6 | `GPS_Init()` | Create GPS data mutex, read saved position / km, register `GPS_OnUrcString()` as callback (`HAL_GNSS_SetLineCallback()`) |
| 7 | `SMS_Init()` | Configure the SMS modem |
| 8 | `HAL_NET_Init()`, `HAL_NET_NitzEnable()` | Init network, enable network time (NITZ) |
| 9 | `HAL_GNSS_SetMode(CFG_GetGnssMode())`, `HAL_GNSS_SetStaticHold(100)`, `HAL_GNSS_SetNoUrcRestartSec(60)` | Remember constellation (command 3), static-hold threshold, silence time before restarting GNSS |
| 10 | `HAL_GNSS_UrcListenerStart()` | Create `gnss_task`: power GNSS, hot start, set mode, send `$CFGDYN`, enable 1-second URCs |
| 11 | `INDICATION_TaskStart()` | Create `gpio_status` |
| 12 | `COM_TaskStart()` | Create `com_cmd` (USB virtual COM configuration, when `COM_CFG_ENABLE`) |
| 13 | Create `nasa_reporter`, `SmsRecvTask` | The two main business tasks |

---

## 4. Tasks

| Task | Priority | Stack | Created in | Period / trigger | Work |
|---|---|---|---|---|---|
| `gnss_task` | 10 | 4 KB | [port_gnss.c](port/simcom_a7677s/port_gnss.c) | Every URC (1 second), wait at most 5 seconds (GNSS off while asleep: 60 seconds) | Receive `+CGNSSINFO`, call `GPS_OnUrcString()` (registered in `GPS_Init()` with `HAL_GNSS_SetLineCallback()`); restart GNSS after 60 seconds with no URC; power GNSS per `HAL_GNSS_SetPower()` |
| `nasa_reporter` | 15 | 10 KB | [app_main.c](app/app_main.c) | Continuous loop, 1 second idle each TRACKING pass (deep sleep: 8 seconds, ACC / sensor only) | `NASA_RunStep()`: sleep mode, connect, login, send messages, replay, rules |
| `SmsRecvTask` | 18 | 8 KB | [app_main.c](app/app_main.c) | Wait for SMS URC (1 second timeout, sleep: 60 seconds) | Read SMS → execute command → delete SMS; call `SIM_Poll()` (not while asleep) |
| `gpio_status` | 20 | 4 KB | [app_indication.c](app/app_indication.c) | 0.5 seconds (100 ticks, 200 ticks/second); sleep: wait on queue at most 60 seconds | ACC debounce, LEDs, DOUT, software watchdog check, feed hardware watchdog; ACC interrupt wakes |
| `com_cmd` | 18 | 8 KB | [app_com.c](app/app_com.c) | Wait for data from the USB virtual COM port | Assemble `na,...` / `sa,...` lines → `CMD_Execute()`; `AT...` lines forwarded to the module |
| `fota_task` | 20 | 10 KB | [app_fota.c](app/app_fota.c) | Created only on command 33 | Download and apply firmware |
| `agps_task` | 25 | 4 KB | [port_gnss.c](port/simcom_a7677s/port_gnss.c) | Created only on the first AGPS request | Call `sAPI_GnssAgpsSeviceOpen()` |
| `lbs_task` | 25 | 4 KB | [port_gnss.c](port/simcom_a7677s/port_gnss.c) | Created only on the first LBS request (GPS lost) | Call `sAPI_LocGet()` for cell-tower position |
| `usb_log` | 100 | 3 KB | [port_log.c](port/simcom_a7677s/port_log.c) | Created only on the first `debug,1` | Copy logs to the USB COM port |
| `ntp_sync` | 130 | 3 KB | [app_utils.c](app/app_utils.c) | Created only when RTC is invalid | Currently **does not actually sync** (logs only) |

Shared conventions:

- Only `nasa_reporter` writes to the Server socket. Another task that wants to send to the Server must leave data for this task to pick up (for example `FOTA_TakeServerResult()`).
- GPS data shared between `gnss_task` and other tasks is protected by mutex `s_gpsDataMutex`; always read via `GPS_Snapshot()`.
- Configuration is protected by a mutex in `app_cfg.c`; changes are written to storage within 10 seconds (`CFG_FlushDirty()`).

```mermaid
graph TD
    Main["APP_Main"] --> GNSS["gnss_task (10)"]
    Main --> NASA["nasa_reporter (15)"]
    Main --> SMS["SmsRecvTask (18)"]
    Main --> GPIO["gpio_status (20)"]
    Main --> COM["com_cmd (18)"]
    COM -->|CMD_Execute| CMD
    GNSS -->|GPS_OnUrcString| GPSDATA[("GPS data + mutex")]
    NASA -->|GPS_Snapshot| GPSDATA
    GPIO -->|NASA_SetAcc / GPS_SetAccOn| NASA
    GPIO -->|NASA_IsWatchdogTimeout| RESET["HAL_OS_SysReset"]
    SMS -->|CMD_Execute| CMD["app_cmd"]
    NASA -->|command line from Server| CMD
    CMD -->|FOTA_Request| FOTA["fota_task (20)"]
    NASA -->|GPS_AgpsPoll → HAL_GNSS_AgpsRequest| AGPS["agps_task (25)"]
```

---

## 5. `NASA_RunStep()` state machine

[app_nasa.c](app/app_nasa.c). Each call: feed the watchdog, `SleepPoll()` (enter / leave sleep, section 15), apply a SIM change if any, check 15-minute disconnect, write dirty configuration (every 10 seconds), then run the current state.

```mermaid
stateDiagram-v2
    [*] --> STATE_INIT
    STATE_INIT --> STATE_CONNECT : PDP OK
    STATE_INIT --> STATE_ERROR_RETRY : PDP error
    STATE_INIT --> STATE_INIT : device disabled (en=0), idle 10 s
    STATE_CONNECT --> STATE_LOGIN : socket OK
    STATE_CONNECT --> STATE_ERROR_RETRY : connect error
    STATE_LOGIN --> STATE_TRACKING : ACK !NASA,1 received
    STATE_LOGIN --> STATE_ERROR_RETRY : send error / ACK wait over 30 s
    STATE_TRACKING --> STATE_TRACKING : every 1 s
    STATE_TRACKING --> STATE_ERROR_RETRY : socket drop / send error
    STATE_TRACKING --> STATE_INIT : device disabled / SIM change
    STATE_ERROR_RETRY --> STATE_INIT : after 30 s
```

| State | Function | Work | When there is no session |
|---|---|---|---|
| `STATE_INIT` | `Handle_StateInit` | Activate PDP; call `TriggerNtpSyncIfNeeded()` | `OfflineSample()` |
| `STATE_CONNECT` | `Handle_StateConnect` | Open socket to `CFG_GetServerHost():Port` | `OfflineSample()` |
| `STATE_LOGIN` | `Handle_StateLogin` | Send `!NASA,1`, wait for ACK up to 30 s (`NASA_LOGIN_ACK_TIMEOUT_SEC`) | `OfflineSample()` every second |
| `STATE_TRACKING` | `Handle_StateTracking` | See section 6 | — |
| `STATE_ERROR_RETRY` | inside `NASA_RunStep` | Close socket, wait 30 s (`ERROR_RETRY_DELAY_SEC`) | `OfflineSample()` every second |

`OfflineSample()` keeps the journey continuous when there is no session: it runs the park/stop and driving rules and writes positions to the blind-spot buffer on the same period as live sending.

---

## 6. `STATE_TRACKING` loop

```mermaid
flowchart TD
    A["Idle 1 s"] --> B{"Device enabled?"}
    B -- "No" --> B1["Close socket → STATE_INIT"]
    B -- "Yes" --> C["Network_RecvPoll: send pending FOTA result,<br/>read Server ACK / commands"]
    C -- "Socket error" --> C1["STATE_ERROR_RETRY"]
    C --> D["GPS_AgpsPoll: download AGPS if fix has been missing for a long time"]
    D --> E["Replay backup → !NASA,7<br/>(at most 5 records / loop)"]
    E --> F["Day change: clear daily counters, msgId = 1<br/>Reset schedule command 32"]
    F --> G["GPS_Snapshot → ParkRules (!NASA,6)<br/>→ LxltRules (!NASA,5)"]
    G --> H{"ACC state changed?"}
    H -- "Yes" --> H1["Send !NASA,2 immediately"]
    H -- "No" --> I{"Period due?"}
    I -- "ACC off" --> I1["Stopped period (default 300 s)"]
    I -- "ACC on" --> I2["Period by turn angle (table below)"]
    H1 --> J["SendTrackOrBackup"]
    I1 --> J
    I2 --> J
    J -- "Send OK" --> K["msgId++"]
    J -- "Error" --> L["Save backup → STATE_ERROR_RETRY"]
```

Send period when ACC is on (`GetAdaptivePeriodSec`):

| Condition | Period |
|---|---|
| Speed below 3 km/h, or no previous heading | Moving period (default 10 s) |
| Heading change ≥ 30° versus the previous message | 2 s |
| Heading change ≥ 15° | 50% of the moving period, minimum 5 s |
| Otherwise | Moving period |

“ACC on” here is `IsAccOn()` according to command-8 mode: 0 = GPS speed only, 1 = ACC wire only (default), 2 = wire or speed.

---

## 7. `!NASA` protocol

Each message ends with `*<checksum>` then `\r` (the login message ends with `\r\n`). `msgId` increments after each successfully sent message and returns to 1 on a day change.

| Code | Meaning | Format (before `*checksum`) |
|---|---|---|
| `!NASA,1` | Login | `msgId, datetime, IMEI, ICCID, plate, HW, FW, login code, reset reason` |
| `!NASA,2` | Periodic position | `msgId, datetime, lat, lon, speed, status, CSQ, satellite count, daily km (unit 10 m), heading, voltage, 0,0,0,` |
| `!NASA,5` | Driving session (5-1 / 5-2 / 5-3) | `msgId, datetime, type, driver name, GPLX, login time + position, continuous driving minutes, daily driving minutes, [logout time + position], over-4-hour count, distance (m)` |
| `!NASA,6` | Park/stop (6-1 / 6-2 / 6-3) | `msgId, datetime, driver name, GPLX, park start time, type, park end time, lat, lon, parked seconds, daily park count` |
| `!NASA,7` | Catch-up from backup | Same as `!NASA,2`; datetime is when the record was stored |

A Server command reply is not a `!NASA` message: `ServerCmdReply()` ([app_network.c](app/app_network.c)) sends the `app_cmd` reply verbatim with `\r\n` (for example `sa,2 dieu khien ra: bat`).

Status bits (`BuildDeviceStatus`, [app_config.h](app/app_config.h) `ST_*`):

| Bit | Meaning | Bit | Meaning |
|---|---|---|---|
| 0 | GPS has a fix | 6 | Over 120 km/h |
| 1 | External flash OK | 7 | Continuous driving over 4 hours |
| 2 | ACC on (per command 8) | 8 | Battery ≥ 10.5 V |
| 5 | Driver logged in | 3, 4, 9–12 | Unused (door, A/C, fuel, temperature, SOS) |

Voltage: `NASA_GetVoltage()` reads ADC2 (average of 8 samples), multiplies by 23 (220 kΩ / 10 kΩ divider, max ~27.6 V; the schematic says 7.5 kΩ but the board is fitted with 10 kΩ); if every sample fails, 12.0 V is used.

### Reset reason (last field of `!NASA,1`)

Form `R-<major>.<minor>` (`DetectResetReason()`, [app_nasa.c](app/app_nasa.c)). Older firmware only sent `R-0.0` / `R-2.0` / `R-3.0`.

Major part, from the PMIC (`sAPI_GetPowerUpEvent`):

| Code | Meaning |
|---|---|
| `R-2` | Powered on by reset pin or power apply (hardware: power loss / dip, hardware watchdog) |
| `R-3` | Software reset (`sAPI_SysReset`) |
| `R-0` | Other reason (RTC alarm, PMIC fault) |

Minor part, case 1: firmware reset itself and wrote the reason to `C:/rv26_rst.dat` (`NASA_SysReset`, `RST_CAUSE_*` codes in [app_config.h](app/app_config.h)):

| Code | Meaning |
|---|---|
| `R-3.60` | `reset` / `reset#` command (SMS, TCP) |
| `R-3.61` | Command 9 |
| `R-3.62` | Reset schedule command 32 |
| `R-3.63` | Server disconnect longer than `NET_DISCONN_RESET_SEC` (15 minutes) |
| `R-3.64` | FOTA download finished, reboot to apply |
| `R-3.65` | Software watchdog: `nasa_reporter` idle more than 180 s (awake) |
| `R-3.66` | Software watchdog: same, while in deep sleep |
| `R-2.67` | `gnss_task` hung more than `GNSS_TASK_HANG_SEC` (120 s), stopped feeding the hardware watchdog |
| `R-3.68` | `abort()`: crash / assert in the SDK or C library |

Minor part, case 2: no reason file. Two digits = PMIC power-up code then previous power-down code (`sAPI_GetPowerDownEvent`):

| First digit (power-up) | Meaning | Second digit (previous power-down) | Meaning |
|---|---|---|---|
| 1 | Reset pin (usually hardware watchdog) | 0 | Could not read |
| 2 | Power apply / power key | 1 | Power key held |
| 3 | Software reset | 2 | RTC voltage (VRTC) low |
| 4 | RTC alarm | 3 | Over-temperature |
| 5 | PMIC fault | 4 | VSYS undervoltage |
| 0 | Could not read | 5 | PMIC watchdog timeout |
| | | 6 | Reset pin held |
| | | 7 | VSYS overvoltage |
| | | 8 | Unknown (PMIC did not record) |

Common codes:

| Code | Meaning |
|---|---|
| `R-2.24` | Power re-applied after VSYS undervoltage: power / wiring / buck fault |
| `R-2.27` | Power re-applied after VSYS overvoltage |
| `R-2.15` | Reset pin + PMIC watchdog timeout: firmware hung |
| `R-2.18`, `R-2.28` | Reset pin / power apply, PMIC did not record the power-down reason: unclear, UART log needed |
| `R-3.38` | Software reset not via `NASA_SysReset`: SDK reset itself (system fault) |

---

## 8. GPS flow ([app_gps.c](app/app_gps.c))

Every second `gnss_task` delivers a `+CGNSSINFO` line to `GPS_OnUrcString()`. Processing order:

1. **Parse the URC line into a sample** (`GnssSample_t`): `TryParseCgnssInfoUrc` (primary) or `TryParseCgpsInfoUrc`. Take latitude, longitude, speed, heading, UTC time, HDOP (9th field after N/S), satellite count = sum of constellations (GPS + GLONASS + GALILEO + BEIDOU). Lines that are not these two forms are only scanned for UTC time; coordinates are not taken. Every sample goes through a single function `ApplySample()` (a “no fix” line goes through `ApplyNoFix()`), which performs steps 2–5 below.
2. **Moving / stopped filter** (`FilterMovingStatus`): speed above the threshold (default 3 km/h, command 10) continuously for 3 s is moving; below the threshold for 10 s is stopped; park state and drift after ACC off are tracked (table below).
3. **Odometer** (`UpdateOdometer`): add only while moving; drop jumps longer than the allowed speed over the elapsed time; if GPS is lost for less than 30 s (`ODOM_GPS_LOSS_TIMEOUT_SEC`), reconnect from the old reference point when it returns; after 30 s drop the reference point (log once).
   - **Day change** (`DailyRolloverPoll` → `ResetDailyCountersIfNeeded`, app_nasa.c): runs every awake loop in every state, without waiting for Server login, so blind-spot records, the login message, and the first message of the new day already carry km 0 and msgId 1. The day is compared as `YYYYMMDD` (key `lmday`; old configuration that stored only day 1..31 is converted automatically). After boot, the RTC date is trusted only after GNSS / Server time is available, or after more than 600 s uptime (`DAY_RTC_TRUST_UPTIME_SEC`). If the RTC date goes backward, counters are not reset. Reset: daily km to 0, park count, daily driving minutes, over-4-hour count, msgId to 1. A driving session that crosses midnight keeps the distance already driven in message 5 (the session start mark is shifted with the old daily km).
4. **Stationary anchor** (`ApplyStationaryAnchor`): the position sent while stopped / parked is the average of good samples.
5. **Debug log** (`GpsDebugOnSample`, enabled by `GNSS_DEBUG`).

Park state by `accMode` (command 8):

| accMode | Enter park | Leave park |
|---|---|---|
| 0 | Stopped continuously for 600 s | Moving above threshold for 3 s and left the anchor by ≥ 15 m |
| 1 (default) | ACC off and speed ≤ threshold (if drifting, wait); fallback 600 s | Same as above; if ACC is still off, must leave the anchor by ≥ 150 m (towing / carrying the vehicle) |
| 2 | Same as 1 | Same as 1 |

Anchor:

| Rule | Value | Constant |
|---|---|---|
| Anchor when | Parked, or already stopped (not moving) and not drifting after ACC off | — |
| Samples included | HDOP ≤ 2.5 (missing HDOP treated as good) | `ANCHOR_MAX_HDOP` |
| Drop far samples | More than 25 m from the average, after the first 10 samples | `ANCHOR_OUTLIER_KM`, `ANCHOR_MIN_SAMPLES_FOR_REJECT` |
| Restart the anchor | 30 consecutive good samples rejected | `ANCHOR_RESTART_REJECTS` |
| Freeze | After 900 samples (15 minutes) | `ANCHOR_MAX_SAMPLES` |

GNSS chip configuration (from *A76xx Series Open SDK GNSS Application Note V1.02*):

| Item | How | Notes |
|---|---|---|
| Power on | `sAPI_GnssPowerStatusSet(ON)` exactly once | Powering on twice breaks dynamic loading |
| Hot start | `sAPI_GnssStartMode(SC_GNSS_START_HOT)` | |
| Constellation | `sAPI_GnssModeSet`, command 3: 1 GPS+BDS+QZSS (default), 2 BDS, 3 GPS+QZSS | Domestic build has no Galileo / GLONASS |
| Static hold | `$CFGDYN,h02,1,100`: speed < 100 cm/s, chip holds position | UC6228CI chip does not store this command; resend on every power-on |
| AGPS | `GPS_AgpsPoll()`: Server session present, no fix after 60 s, time valid, ≥ 2 hours since last → `agps_task` | Manufacturer recommends ≤ 12 times/day |
| URC | `sAPI_GnssInfoGet(1)` | `+CGNSSINFO` every second |

`GPS_Snapshot()` returns a copy of the data; when GPS is lost it keeps the last valid position with `valid = 0`; if there has never been a fix it is 0,0.

---

## 9. Business rules (pure C)

The two modules receive data only through parameters (GPS snapshot, tick, time) and do not call HAL.

**Park/stop** ([app_park_rules.c](app/app_park_rules.c), message 6):

| Event | When |
|---|---|
| 6-1 | Vehicle switches to parked |
| 6-2 | Still parked, every `parkConfirmSec` seconds (command 26, default 60, max 900). During deep sleep: not sent; parked seconds still accumulate when awake |
| 6-3 | Vehicle starts moving again; not earlier than 5 s after 6-1 (`PARK_FRAME_GUARD_SEC`) |

**Driving session** ([app_lxlt_rules.c](app/app_lxlt_rules.c), message 5):

| Event | When |
|---|---|
| 5-1 | Vehicle starts moving (opens the session) |
| 5-2 | Every 60 s during the session (`WORK_PERIODIC_SEC`) |
| 5-3 | Stopped ≥ 15 minutes (`WORK_LOGOUT_STOP_SEC`); logout time / position is when the vehicle started stopping; the 15-minute wait is not counted as driving time |
| Bit 7 | Continuous driving over 240 minutes (`WORK_LXLT_LIMIT_MIN`) |

Messages 5 and 6 generated when there is no Server session are dropped (not stored in backup); state is still updated so the next message is correct.

---

## 10. Blind-spot buffer ([app_backup.c](app/app_backup.c))

External flash layout (4 KB sectors):

| Sector | Contents |
|---|---|
| 0, 1 | Configuration (primary, copy) — [app_cfg.c](app/app_cfg.c) |
| 2, 3 | Queue header log, 256 slots, used alternately |
| 4 onward | 128-byte record ring (32 slots / sector), 65,408 slots |

| Mechanism | Detail |
|---|---|
| Record | Position data + sequence number + CRC32 (`FLASH_SLOT_MAGIC` = `REC1`) |
| Write | Check slot empty first, read back and compare after; skip a bad slot, at most 3 consecutive slots then drop the record |
| Header | Saved after every 16 records and after every replay pass; at boot, scan forward by sequence number |
| Ring full | Erase the oldest sector (32 slots) |
| Replay | `ReplayBurst`: at most 5 records / TRACKING loop, removed from the queue only after a successful send |
| Drop record | No valid time / position, or bad CRC |
| Fallback | No flash: file `C:/rv26_bak.dat`, at most 2,000 slots, header saved after every record |
| Status | `Backup_GetStatus` (command 29: `FL BK ERR`), `Backup_GetMedia` (power LED) |

---

## 11. Inputs / outputs ([app_indication.c](app/app_indication.c))

| Signal | Pad | Handling |
|---|---|---|
| ACC_IN | 28 (GPIO_09, pin 52) | Low = on; state change after 6 stable cycles (~3 s); on read error keep the old state and log |
| DOUT | 77 (GPIO_08, pin 48) | Follows command-2 configuration, rewritten every cycle; through open-collector Q4 to J2 pin 4 |
| GNSS LED (LED_GPS) | 80 (GPIO_00, pin 4) | Blink when ≥ 5 satellites, solid when fewer |
| Network LED (LED_NET) | 74 (GPIO_03, pin 7) | Blink = logged in to Server; solid = has signal; off = no signal |
| Power LED (LED_MEM) | 32 (GPIO_01, pin 5) | Blink = backup on external flash; solid = file inside the module; off = cannot store |
| Flash CS | 17 (GPIO_35/SSP0_CS, pin 12) | Wired directly to CS# (level 0 = select); driver drives it and tries the opposite level |
| LIS3DSH INT1 | 12 (GPIO_14, pin 36) | Motion interrupt (SM2 3-axis delta, fallback SM1), falling edge; wakes from sleep |

Silent mode (command 11) turns all 3 LEDs off. Each task cycle also checks `NASA_IsWatchdogTimeout()`.

---

## 12. Control commands ([app_cmd.c](app/app_cmd.c))

Commands from SMS ([app_sms.c](app/app_sms.c)) or the Server ([app_network.c](app/app_network.c)) all enter `CMD_Execute()`. `na,<code>,...` sets, `sa,<code>` reads; the reply goes back to the same source (SMS to the sender, Server as a text line on the same socket). Old commands `reset` / `reset#` and `update,...` are still accepted.

| Code | Function | Example |
|---|---|---|
| 1 | Server IP and port | `na,1,103.57.209.16,2590` |
| 2 | DOUT output | `na,2,1` / `na,2,0` |
| 3 | GNSS constellation | `na,3,1` (GPS+BDS+QZSS), `2` (BDS), `3` (GPS+QZSS) |
| 4 | Moving / stopped send period (5–3600 s) | `na,4,10,300` |
| 8 | ACC mode | `na,8,0|1|2` |
| 9 | Reboot | `na,9` |
| 10 | Moving / stopped speed threshold | `na,10,3` |
| 11 | Silent mode | `na,11,1` |
| 12 | Replay old data | `na,12,<from>,<to>` |
| 14 | Driver login / logout (toggle) | `na,14` |
| 17, 18 | Owner phone numbers 1, 2 | `na,17,<number>` |
| 25 | Driver name, GPLX (license number) | `na,25,<name>,<GPLX>` |
| 26 | Park report 6-2 period | `na,26,60` |
| 27 | Current position (Google Maps link) | `sa,27` |
| 29 | Device information | `sa,29` → `RV4G <IMEI> <ICCID> GSM GPS server port connection ACC FL BK ERR SIM` |
| 32 | Scheduled auto-reset | `na,32,<day count>,<hour>` |
| 33 | Firmware update / read version | `na,33,<URL>` / `sa,33` |
| 34 | Clear backup | `na,34` |
| 35 | Clear all data | `na,35` |
| 37 | Send SMS on behalf of the device | `na,37,<number>,<content>` |
| 40 | Lock / unlock configuration | `na,40,close|open` — currently always unlocked (`NASA_LOCK_FEATURE_ENABLE = 0`) |
| 41 | Factory reset | `na,41` |
| 42 | Deep sleep to save the battery: on / off, wait minutes before sleep, periodic wake minutes (0 = off) | `na,42,1,30,360` / `na,42,1,30,0` / `na,42,0` / `sa,42` → `sa,42 ngu sau: bat, cho 30 phut, thuc dinh ky 360 phut, thuc khi ACC bat / rung, dang thuc, acquy 12.6V` |
| 43 | LIS3DSH accelerometer (merged old command 44): shake-wake on / off, +mg, interrupt count, window seconds; `off` / `on` = fully disable / enable the sensor; `sa,43` = configuration + sensor health | `na,43,1,150,3,60` / `na,43,off` / `sa,43` → `sa,43 rung: bat, nguong +150mg (nap 156mg 3truc), 3 ngat/60s, nghieng 8do; cam bien: OK, addr 0x1E, ... self-test PASS ...` |

Every valid `na` / `sa` command (SMS or Server) calls `NASA_WakeRequest()`: if awake, sleep is postponed another 120 s. During deep sleep the radio is off, so commands cannot reach the device.

Command replies remain the original Vietnamese operator strings so the live protocol is unchanged.

---

## 13. Configuration ([app_cfg.c](app/app_cfg.c))

Configuration (`AppConfig_t`) is stored in two places on every `CFG_Save()`:

1. External flash sectors 0 and 1: whole struct + CRC (`CFG_FLASH_MAGIC` = `NASA`).
2. File `C:/rv26.cfg` as `key=value`: `host port plate pmove pstop acc spdth silent dout ph1 ph2 ph3 park rsd rsh lock en days dname dlic dlog lmday gnss slp slpd slpp`.

On load, flash is preferred; if both sectors fail CRC (for example the struct just gained a field such as `gnssMode`, or the 3 sleep fields `sleepEnabled` / `sleepDelaySec` / `sleepWakeSec`) the file is read; if the file is also missing, defaults are used. An old file without `slp*` takes defaults from [app_config.h](app/app_config.h); out-of-range values also fall back to defaults.

---

## 14. Firmware update ([app_fota.c](app/app_fota.c))

| Filename at the end of the URL | Type | How it is applied |
|---|---|---|
| `customer_app.bin` | Application | App downloads it itself (HTTP / HTTPS / FTP), checks CRC, resets so the bootloader can apply it |
| Any other name | System (differential package from `adiff.exe`) | SDK downloads; at 100% it resets; no progress for 20 minutes reports an error |

Retry at most 3 times, 10 s apart. The result is reported to the command source; on failure the running firmware is left unchanged.

---

## 15. Deep sleep to save the vehicle battery

Purpose: a vehicle left off for a long time should not drain the battery. While asleep, the device stops every task: disconnect Server, radio off, GNSS off, LEDs off. Only the ACC pin and accelerometer are still read to know when to wake.

The logic is in `SleepPoll()` and `SleepDeepStep()` in [app_nasa.c](app/app_nasa.c). Hardware goes through HAL: `HAL_OS_SystemSleepEnable()` (`sAPI_SystemSleepSet`), `HAL_GPIO_WakeupEnable()` (`sAPI_GpioConfig` + `sAPI_GpioWakeupEnable`), `HAL_NET_SetFlightMode()` (CFUN=4 / CFUN=1), `HAL_GNSS_SetPower()` (gnss_task powers the chip off / on).

```mermaid
stateDiagram-v2
    [*] --> AWAKE
    AWAKE --> SLEEP : ACC off + stationary ≥ wait time (30 minutes, weak battery 60 s), backup replayed, hold-awake elapsed → send last !NASA,2, disconnect Server, CFUN=4, GNSS off
    SLEEP --> SLEEP : every 8 s read ACC pin + LIS3DSH interrupt, feed watchdog
    SLEEP --> AWAKE : ACC pin on / enough shake interrupts / sleep disabled by command 42 → CFUN=1, GNSS on, log in again, send !NASA,2
    SLEEP --> PERIODIC : periodic wake interval elapsed (default 6 hours) → CFUN=1, GNSS on, login
    PERIODIC --> SLEEP : !NASA,2 sent and backup replayed, or 180 s elapsed (store blind-spot)
    PERIODIC --> AWAKE : ACC on / vehicle moving / FOTA / SMS or Server command
```

| Condition | Value | Where |
|---|---|---|
| On / off | Default on | `SLEEP_ENABLE_DEFAULT`, command 42 |
| Wait before sleep | 30 minutes (1 minute to 24 hours) | `SLEEP_DELAY_SEC_DEFAULT`, command 42 |
| Periodic wake | Every 6 hours from sleep entry (5 minutes to 24 hours, 0 = off), send 1 `!NASA,2` then sleep again; at most 180 s each time | `SLEEP_WAKE_PERIOD_SEC_DEFAULT`, `SLEEP_PERIODIC_AWAKE_MAX_SEC`, command 42 (key `slpp`) |
| Stay awake after shake wake / false ACC interrupt | 120 s | `SLEEP_EVENT_HOLD_SEC` |
| Weak battery | Below 11.0 V on 3 consecutive readings (every 10 s, only while awake and ACC off) → sleep after 60 s; recovered when it rises to 11.3 V | `SLEEP_LOW_BATT_*` |

Sleep only when the ACC wire is trusted: `accMode` 1, or 2 and the wire has reported ON at least once since boot. A vehicle with no ACC wiring (`accMode` 0) never sleeps, because while asleep nothing except the ACC wire and the shake sensor can detect that the vehicle is moving. Sleep is also skipped during FOTA, when the device is disabled (`en=0`), or when GPS reports the vehicle moving.

On entering sleep (`SleepEnter`):

1. Send a last `!NASA,2` position (if there is no Server session, store it in the blind-spot buffer), write backup and configuration to storage.
2. Close the Server socket, `STATE_INIT`.
3. Turn the radio off with CFUN=4 (airplane mode, SIM still powered).
4. Turn GNSS off, load the LIS3DSH shake threshold (command 43), allow system sleep.

While asleep:

| Task | While asleep |
|---|---|
| `nasa_reporter` | `SleepDeepStep()`: idle 8 s (`SLEEP_POLL_SEC`), feed software + hardware watchdogs, read ACC pin and INT1 interrupt. Does not run the state machine, park / driving rules, message send, or CSQ read |
| `gpio_status` | LEDs off, wait on the queue at most 60 s (`SLEEP_IDLE_TASK_SEC`); each wake only watches for `nasa_reporter` hung 180 s. Does not debounce ACC, read CSQ, or feed the hardware watchdog. `INDICATION_Wake()` wakes it immediately on leaving sleep |
| `gnss_task` | GNSS off, wait for URC at most 60 s / loop; `HAL_GNSS_SetPower(1)` sends an empty message to power on immediately |
| `SmsRecvTask` | Does not call `SIM_Poll()` (radio off is easily mistaken for SIM removal), waits 60 s / loop |
| `agps_task`, `ntp_sync` | Wait 60 s / loop instead of 1 s |
| Module | System sleep; wakes only on the timers above and GPIO interrupts. The module does not sleep while USB is plugged in |

Wake (ACC and accelerometer only; radio is off so SMS / Server commands cannot arrive):

| Source | How | Latency |
|---|---|---|
| ACC on | Each `SleepDeepStep` loop reads the ACC pin directly (active-low); if on, read again after 100 ms then wake. Falling-edge interrupt (`AccWakeIsr`) only wakes earlier; if the pin is still high it is treated as a false interrupt, logged, and sleep resumes | ≤ 8 s |
| Shake / towed, carried | LIS3DSH SM2 (\|a − g\| on all 3 axes; if self-check fails, SM1 \|a\| > largest axis + delta) → INT1 (pad 12, pin 36), interrupt latched low so reading the pin also sees it; `MOTION_WAKE_EVENTS` interrupts within `MOTION_WAKE_WINDOW_SEC` (command 43) | ≤ 8 s per interrupt |
| Tilted (crane, gentle tow) | Each `SleepDeepStep` loop reads the gravity vector, differs by > `MOTION_TILT_DEG` (8°) from sleep entry, still differs when read again after 1 s | ≤ 9 s |

After wake: CFUN=1, GNSS on, wake `gpio_status`, then `STATE_INIT` → PDP → connect → login → send `!NASA,2` immediately. A shake / tilt wake restarts the full wait. While awake with ACC off, `NoAccMovePoll()` checks GPS speed and distance from the park location: above threshold for 10 s and ≥ 50 m → send immediately, period as when moving, do not sleep, SMS the owner (`NOACC_MOVE_*`); stationary 300 s or ACC on ends it. Time from ACC on to the first message ≈ 8 s + network registration time.

Watchdogs and hang counters while asleep:

| Mechanism | Why it does not reset by mistake |
|---|---|
| 16 s hardware watchdog | `nasa_reporter` feeds it every 8 s (instead of `gpio_status`, which is waiting) |
| `GNSS_TASK_HANG_SEC` 120 s | `gnss_task` still loops every ≤ 60 s; GNSS is off on purpose so it does not restart itself for silence; while asleep `gpio_status` does not apply this criterion |
| `nasa_reporter` 180 s | Fed every 8 s; `gpio_status` still checks every 60 s, so if `nasa_reporter` hangs while asleep it still resets |
| `CheckNetworkDisconnTimeout` 15 minutes | Does not run while asleep; restarts from zero on wake |

Logs (filter on `[SLEEP]`):

```
[SLEEP] ACC off & still: sleep after 1800s
[SLEEP] enter: ACC off & still 1800s, V=12.4, server=1 -> last report, server off, radio off, GNSS off, tasks idle
[SLEEP] last report sent
[NET] CFUN=4 OK
[SLEEP] system sleep enable ret=0 (now=1, usb=0)
[GNSS] power off (sleep)
[SLEEP] asleep 600s: sleep flag=1 usb=0 V=12.4
[SLEEP] motion #1/3 in 60s window (OUTS1=0x..)
[SLEEP] ACC interrupt but pin 37 high (ACC off) -> ignore, usb=0
[SLEEP] exit: ACC interrupt after 7260s asleep, V=12.3 -> radio on, GNSS on, tasks resume
[NET] CFUN=1 OK
[GNSS] power on (wake)
[SLEEP] no server -> store last position to backup
```

Not yet checked on the device: sleep current (USB must be unplugged when measuring), network re-registration time after CFUN=4 → 1, and whether pad 28 (ACC) / pad 12 (INT1) can wake the module (the `[GPIO] wakeup` line at boot). If the pads cannot wake it, the device still wakes by reading the pins every 8 s.

---

## 16. Self-recovery

| Condition | Action | Where |
|---|---|---|
| `nasa_reporter` does not feed the watchdog for 180 s | Reset | `gpio_status` |
| Server session lost continuously for 15 minutes (sleep time not counted) | Reset | `CheckNetworkDisconnTimeout` |
| `gpio_status` / whole application hung, or `gnss_task` does not complete a loop for 120 s (`GNSS_TASK_HANG_SEC`) | 16 s hardware watchdog (`HW_WDT_PERIOD_REG`) resets; enabled only after `NASA_Init` | [app_indication.c](app/app_indication.c), `HAL_OS_HwWatchdog*` |
| No GNSS URC for 60 s (`GNSS_NO_URC_RESTART_SEC`) | Power-cycle GNSS, reconfigure from scratch | `gnss_task` |
| No bytes from the Server for `SERVER_SILENT_RECONNECT_SEC` seconds (currently = 0: off, because the Server only returns the login ACK, so this used to disconnect for no reason every 10 minutes) | Close socket → STATE_ERROR_RETRY → reconnect and log in again | `Network_RecvPoll` |
| Reset schedule time (command 32) | Reset | `Handle_StateTracking` |
| `abort()` | Reset | [app_main.c](app/app_main.c) |
| SIM not ready on 2 polls (every 5 s), over 30 s | Cycle radio (CFUN 0/1) every 60 s | [app_sim.c](app/app_sim.c) |
| SIM ready again or ICCID changed | Reconfigure SMS, log in again with the new ICCID | `NASA_OnSimChanged` |

---

## 17. Known limitations

| Issue | Impact |
|---|---|
| `ntp_sync` does not call any sync function | Without NITZ, time is available only after a GPS fix; AGPS is skipped until then |
| Reset schedule (command 32) ignores the day count and can reset repeatedly during minute `<hour>:00` | Resets every day instead of every N days |
| Configuration lock is hard-disabled | Any number can send commands that change the server, FOTA, wipe data, command 37 |
| Messages 5 / 6 while offline are dropped | Server misses driving / park events in the blind spot |
| Backup storage is chosen only at boot | If flash fails while running, data is lost (power LED off) |

---

## 18. SDK and build

| Item | Value |
|---|---|
| SDK package | SIMCom OpenSDK 11/2024 (repo root, `Makefile`, `config/`, `tools/` follow this package) |
| Kernel / library used | `kernel/A7677S_MANV_1606_V702_OPENSDK`, `sc_lib/A7677S_MANV_1606_V702_OPENSDK` (07/2024 build, unchanged in the 11/2024 package) |
| Toolchain | `arm-none-eabi-gcc` 9.2.1 in `tools/win32/cross_tool/`, SDK cmake + ninja |
| Output | `out/A7677S_MANV_1606_V702_OPENSDK/customer_app.bin` (application FOTA), `burn.zip` (cable flash, includes `system.img` for system FOTA) |

How project code is wired into the SDK build:

- The SDK `CMakeLists.txt` `INCLUDE`s [app/app_sources.cmake](app/app_sources.cmake) instead of the sample `SET(app_src main.c)`; the sample `user_source` library is omitted. `app_sources.cmake` lists `app/` + `port/simcom_a7677s/` sources, adds include paths (`app/`, root, `hal/`, port) and the `-DUSE_LWIP_ERRNO` flag.
- [port_sdk.h](port/simcom_a7677s/port_sdk.h) includes each SDK header explicitly (`simcom_api.h` in the 11/2024 package dropped most includes).
- [port_entry.c](port/simcom_a7677s/port_entry.c) places the `userSpaceEntry` table (section `.userSpaceRegTable`, 10 KB stack, priority 30) so the kernel can find and run `userSpace_Main()`.
- The 84 `sAPI_*` functions in use and their types / constants: [SDK_API_LIST.md](port/simcom_a7677s/SDK_API_LIST.md).

The 11/2024 package also includes variant `A7677S_MANV_1606_V702_OPENSDK_ENORLFSV2` (kernel enables `SC_DRIVER_NORFLASH`, `EXT_FLASH_LFSV2_ENABLE`, `EXT_FS_MOUNT_STARTUP`: auto-mounts external NOR flash as LittleFS v2). The RV26 board uses that same external flash chip via `drv_en25qh64a.c` for configuration (section 13) and the blind-spot buffer (section 10), so this variant is **not used**. Switching would require moving configuration and the blind-spot buffer to files on the kernel LittleFS.

SDK upgrade procedure, SDK file edits, and issues already seen (link script deleted, `simcom_api.h` trimmed): [README.md](README.md) section 15.
