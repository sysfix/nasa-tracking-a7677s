# NASA Tracking — A7677S

Journey-monitoring firmware that runs on the SIMCom **A7677S** 4G module (ASR1606, OpenSDK V702).
The device reads GNSS, sends position to the Server using the `!NASA` protocol, accepts configuration commands over SMS or from the Server, stores catch-up data when the network is down, updates firmware remotely (FOTA), sleeps to save the vehicle battery while parked, and uses a LIS3DSH accelerometer to detect that the vehicle is being shaken or moved while asleep.

- Device name: `RV4G`
- Firmware version: `v1.11.261123` (`NASA_FW_CODE` in [app_config.h](app/app_config.h))
- Default server: `103.57.209.16:2590`

More detailed documents: [NASA_Tracking_Analysis.md](NASA_Tracking_Analysis.md) (logic analysis) and [hal/README.md](hal/README.md) (HAL layer).

## 1. Layers

Application code does not call the SIMCom SDK directly. Every hardware access goes through the HAL layer, so upgrading or changing the SDK only requires editing the HAL implementation in `port/`.

```text
┌──────────────────────────────────────────────────────────────┐
│ APPLICATION  app/: app_main.c, app_*.c, drv_*.c              │
├──────────────────────────────────────────────────────────────┤
│ HAL          hal/hal_*.h  (os, net, gnss, gpio, adc, spi, i2c,│
│              fs, sms, fota, log)                             │
├──────────────────────────────────────────────────────────────┤
│ PORT         port/simcom_a7677s/: port_entry.c (SDK entry),  │
│              port_*.c → calls SDK sAPI_*, board_pins.h        │
├──────────────────────────────────────────────────────────────┤
│ KERNEL       SIMCom OpenSDK (kernel/, sc_lib/)               │
└──────────────────────────────────────────────────────────────┘
```

## 2. Source files

| File | Role |
|---|---|
| [app_main.c](app/app_main.c) | `APP_Main()`: initialize and create the tasks |
| [port_entry.c](port/simcom_a7677s/port_entry.c) | SDK entry: `userSpaceEntry` table; `userSpace_Main()` calls `ApiMapInit()` then `APP_Main()` |
| [app_nasa.c](app/app_nasa.c) | Connection and reporting state machine, `!NASA` packet packing, watchdog, sleep mode (`SleepPoll`, section 11) |
| [app_network.c](app/app_network.c) | PDP, socket to the Server, receive command lines from the Server |
| [app_gps.c](app/app_gps.c) | Parse GNSS data, position snapshot, odometer |
| [app_park_rules.c](app/app_park_rules.c) | Park / stop rules (message 6), pure C |
| [app_lxlt_rules.c](app/app_lxlt_rules.c) | Continuous / daily driving-time rules (message 5), pure C. LXLT is the original name for continuous driving time |
| [app_cmd.c](app/app_cmd.c) | Parse and execute `na,<code>,...` / `sa,<code>` commands |
| [app_sms.c](app/app_sms.c) | Configure the SMS modem, extract SMS content, then hand it to `app_cmd` |
| [app_com.c](app/app_com.c) | Receive commands typed on the USB virtual COM port and hand them to `app_cmd` (section 7) |
| [app_cfg.c](app/app_cfg.c) | Device configuration, stored in file `C:/rv26.cfg` |
| [app_backup.c](app/app_backup.c) | Blind-spot buffer: queue of positions that could not be sent, stored on external flash (see section 9) |
| [app_fota.c](app/app_fota.c) | Firmware update from a URL (command 33) |
| [app_sim.c](app/app_sim.c) | Detect SIM removal / insertion / swap by periodic polling (the module does not report a URC) |
| [app_indication.c](app/app_indication.c) | LEDs, ACC debounce, DOUT output, watchdog supervision |
| [app_utils.c](app/app_utils.c) | Time utilities, NTP sync |
| [drv_en25qh64a.c](app/drv_en25qh64a.c) | Driver for the 8 MB external SPI flash (W25Q64JV / EN25QH64A); probes the SPI channel at startup |
| [drv_lis3dsh.c](app/drv_lis3dsh.c) | LIS3DSH accelerometer driver over I2C: read X/Y/Z, self-test, load the motion-detect state machine (section 12) |
| [app_config.h](app/app_config.h) | All constants: periods, thresholds, GPIO pins, version |

## 3. Startup

`userSpace_Main()` ([port_entry.c](port/simcom_a7677s/port_entry.c)) calls `ApiMapInit()` then `APP_Main()` ([app_main.c](app/app_main.c)). Everything runs once and then finishes, in this order:

1. `ApiMapInit()`, wait `APP_STARTUP_DELAY_SEC` (5 seconds).
2. `EN25_Init()` → `LIS3DSH_Init()` + self-test (skipped if the sensor is absent) → `CFG_Init()` → `GPS_Init()` → `SMS_Init()`.
3. `HAL_NET_Init()`, enable NITZ, start the GNSS listen task.
4. Create the `gpio_status`, `nasa_reporter`, and `SmsRecvTask` tasks.

## 4. Running tasks

| Task | Priority | Stack | Created in | Work |
|---|---|---|---|---|
| `nasa_reporter` | 15 | 10 KB | [app_main.c](app/app_main.c) | Loop `NASA_RunStep()`: connect, log in, send position, receive Server commands |
| `SmsRecvTask` | 18 | 8 KB | [app_main.c](app/app_main.c) | Wait for a new SMS, read it, execute the command, delete the SMS |
| `usb_log` | 100 | 3 KB | [port_log.c](port/simcom_a7677s/port_log.c) | Created only on the first `debug,1`; writes logs to the USB COM port |
| `com_cmd` | 18 | 8 KB | [app_com.c](app/app_com.c) | Wait for data on the USB virtual COM port, assemble lines, execute commands. If there is no data it waits indefinitely and does not keep the module awake |
| `gpio_status` | 20 | 4 KB | [app_indication.c](app/app_indication.c) | 500 ms cycle: ACC debounce, LEDs, DOUT, feed the hardware watchdog. While asleep it only waits (at most 60 seconds per wait) |
| `gnss_task` | 10 | — | [port_gnss.c](port/simcom_a7677s/port_gnss.c) | Receive GNSS data from the SDK and push each line to the `GPS_OnUrcString()` callback (registered by `GPS_Init()` via `HAL_GNSS_SetLineCallback()`) |
| `fota_task` | 20 | 10 KB | [app_fota.c](app/app_fota.c) | Created only on the first command 33; download and apply firmware |
| `ntp_sync` | 130 | — | [app_utils.c](app/app_utils.c) | Created only when the RTC clock is not yet valid |

Only the `nasa_reporter` task writes to the Server socket. Another task that wants to send to the Server (for example a FOTA result) must leave a message for this task to pick up.

## 5. `NASA_RunStep()` state machine

```text
            ┌────────────┐  PDP OK   ┌───────────────┐ socket OK ┌─────────────┐
   ───────► │ STATE_INIT ├──────────►│ STATE_CONNECT ├──────────►│ STATE_LOGIN │
            └─────▲──────┘           └───────┬───────┘           └──────┬──────┘
                  │                          │ error                    │ ACK received
                  │ after 30 seconds         ▼                          ▼
            ┌─────┴─────────────┐   error ┌──────────────────────────────────┐
            │ STATE_ERROR_RETRY │◄────────┤ STATE_TRACKING (loop every 1 s)  │
            └───────────────────┘         └──────────────────────────────────┘
```

Each `STATE_TRACKING` loop does the following, in order:

1. `Network_RecvPoll()`: send any pending FOTA result, read and execute commands from the Server.
2. Replay the backup queue as message 7 (at most 5 items per pass).
3. Check for a day change (clear daily counters) and the scheduled auto-reset (command 32).
4. Take a GPS snapshot, run the park/stop rules and the driving rules.
5. Compute the send period: ACC off uses the stopped period; ACC on uses the moving period, shortened when the vehicle changes heading (≥15° halves it, ≥30° uses 2 seconds, applied from 3 km/h). When LIS3DSH is present, lateral acceleration that confirms the vehicle is entering a turn shortens the period from the start of the turn (section 12).
6. When due, or when an immediate send is requested, send the message; if the send fails, write it to backup.

When there is no Server session yet (after PDP activation, after connect, while waiting for the login ACK, or in `STATE_ERROR_RETRY`), the device still runs the park/stop and driving rules and writes positions to backup on the same period as step 5. Messages 5 and 6 generated at this time are not stored (they are dropped), but driving-session and park state are still updated so the next message after the network returns is still correct.

### Moving / stopped filter, speed-noise rejection when ACC is on

Moving / stopped / parked state is filtered in `FilterMovingStatus()` ([app_gps.c](app/app_gps.c)) and used for the send period, speed-based ACC (accMode 0 / 2), message 5 (driving time), message 6 (park/stop), and km. When the vehicle is stationary, the position that is sent is the **anchor point** = average of good GPS samples while stopped (samples with HDOP > 2.5, jumps farther than 25 m, and samples with speed above the threshold are dropped).

A vehicle idling in place (traffic light, waiting for a passenger, accMode 0 not yet at 10 minutes to become parked) can report 5–26 km/h in the city while the position only jitters around the stop. Previously, exceeding the command-10 threshold for 3 continuous seconds was enough to report the vehicle as moving. Now a stopped / parked vehicle switches to **moving** only when all of the following hold:

| Condition | Constant ([app_config.h](app/app_config.h)) | Default |
|---|---|---|
| Speed > command-10 threshold continuously | `MOVING_CONFIRM_SEC` | 3 seconds |
| Trustworthy sample: ≥ 5 satellites, HDOP ≤ threshold. A bad sample does not count as over-threshold (the count restarts) but also does not cancel the stopped / parked count | `MOVING_START_MAX_HDOP` | 4.0 (0 = off) |
| Stopped, ACC on: distance from the anchor ≥ threshold on N consecutive samples | `MOVING_ACC_ON_MIN_DISPLACEMENT_KM`, `MOVING_DISP_CONFIRM_SAMPLES` | 20 m, 2 samples (0 m = off, speed only as before) |
| Parked (ACC turned back on, or accMode 0): distance from the anchor | `MOVING_MIN_DISPLACEMENT_KM` | 15 m |
| ACC off, parked: distance from the anchor (towing / carrying the vehicle) | `PARKED_ACC_OFF_MIN_DISPLACEMENT_KM` | 150 m |

- If there is no anchor yet (never had a fix while stopped, for example starting mid-route), only speed is considered.
- A vehicle that is **already moving** is not affected by the conditions above: slowing down / high HDOP does not drop the moving state; it still needs to stay below the threshold for `STOPPED_CONFIRM_SEC` (10 seconds) to become stopped.
- Km: while stationary, the odometer reference point is the anchor, so when moving is confirmed the stretch from the stop to that point (≈ 20–40 m) is still added; km is not lost on each departure.
- Consequence: a real departure is recognized as moving a few seconds later than before (the vehicle must travel ~20 m). A smaller threshold is more sensitive but easier for urban position noise (typically 10–30 m) to fool; a larger threshold is more certain but slower.
- The GNSS chip still uses static-hold mode (`GNSS_STATIC_HOLD_CMS` = 100 cm/s ≈ 3.6 km/h), filtering small noise inside the chip; larger noise is handled by the filter layer above.
- The accelerometer is not used to confirm that the vehicle is stationary: when ACC is on, engine vibration makes stopped vs slow movement hard to tell apart, the mounting orientation is unknown, and the sensor can be off / faulty (command 43).
- See logs (`debug,1`): `[GNSS/Move] speed noise? ... only Xm from anchor -> stay stopped` (at most once per minute) when speed exceeds the threshold but the vehicle has not left the spot; `[GNSS/Move] start: ... Xm from anchor` when moving is confirmed; `[GNSS/Stat]` prints `moving`, `hdop`, `anchorN` every 30 seconds.

## 6. Protocol messages

| Code | Meaning |
|---|---|
| `!NASA,1` | Login |
| `!NASA,2` | Periodic position |
| `!NASA,5` | Driver working time (5-1 start, 5-2 periodic, 5-3 end) |
| `!NASA,6` | Park / stop (6-1 start, 6-2 still parked, 6-3 end). Not sent while the device is in deep sleep |
| `!NASA,7` | Catch-up data from backup |
| `!NASA,13` | Reply to a Server command (section 7) |

A Server command reply is the message `!NASA,13,<msgId>,<datetime>,<content>,*<checksum>` ending with CR LF (section 7).

## 7. Control commands

Commands from SMS, the Server, or the USB virtual COM port all enter `CMD_Execute()` in [app_cmd.c](app/app_cmd.c). Sending any command wakes the device from sleep so it can process and reply.

### Syntax

```text
na,<code>[,<param 1>[,<param 2>...]]   set / execute (SET)
sa,<code>                              read (GET)
```

- Parameters are comma-separated, with no spaces.
- For configuration commands, both `na` and `sa` reply with the current value after processing. The value is saved immediately to SPI flash (2 sectors) and EFS (`NASA_CFG_FILE`), so it survives reboot.
- Commands that exist only as `na` (9, 12, 34, 35, 37, 41): sending `sa,<code>` does nothing and does not reply.
- A missing required parameter replies `ERROR`. A code that is not in the table replies `ERROR ma lenh khong ho tro`.
- Out-of-range values: commands 4, 10, and 8 keep the old value; commands 26, 32, 42, and 43 clamp to the nearest limit.

### Replies

| Source | Reply form |
|---|---|
| SMS | Sent verbatim back to the originating number, for example `sa,10 nguong van toc: 3 km/h` |
| Server | `!NASA,13,<msgId>,<datetime>,<content>,*<checksum>` + CR LF; the `sa,<code> ` prefix is stripped from the content |
| USB COM | Printed verbatim like SMS, with CR LF |

The command replies themselves are still the original Vietnamese operator strings (unaccented). They are part of the live command protocol, so this translation leaves them unchanged.

### Permissions (command 40)

Default `NASA_LOCK_FEATURE_ENABLE 0` in [app_config.h](app/app_config.h): every source may change every setting. When set to 1 and configuration is locked (`na,40,close`), commands 1, 17, 18, 33 (and the old `update` command) are accepted only from the Server or from owner phone 1 / 2. Other sources receive `Ban khong co quyen thuc hien chuc nang nay`. Command 41 is always checked, even when the lock feature is off: if configuration is locked it is accepted only from the Server, the USB COM port, or owner phone 1 / 2.

The USB COM port is treated like the Server: configuration lock does not block it, because a cable must be plugged directly into the device.

### Configuration over the USB virtual COM port

1. Plug the USB cable into the computer. In Device Manager, under Ports (COM & LPT), find the module AT port (names such as `SIMCom HS-USB AT Port` or `ASR Modem AT`, depending on the driver).
2. Open that port with PuTTY, Tera Term, or Hercules. Baud rate has no effect on the USB port; leave the default 115200 8N1.
3. Type a command as you would in SMS, then Enter, for example `sa,29` or `na,1,103.27.60.10,9999`. The reply is printed immediately under the command line.

```text
sa,10
sa,10 nguong van toc: 3 km/h
```

- The firmware echoes typed characters (`COM_ECHO 1`) and understands Backspace. When sending commands from a script, set `COM_ECHO 0` so the command is not echoed back. When sending from Hercules “Send”, remember to add CR or LF at the end.
- A line that does not start with `na,` / `sa,` (other than `reset`, `update,<url>`, and `debug`) replies `ERROR lenh phai bat dau bang na, hoac sa,`. A line longer than 255 characters replies `ERROR lenh qua dai`.
- When this feature is enabled, the firmware receives all data on the USB AT port. Lines that start with `AT` are forwarded to the module AT handler (`sAPI_AtSend`). If AT commands return no result, set `COM_CFG_ENABLE 0` in [app_config.h](app/app_config.h) to give the port back to the module.
- When the task starts, the port prints `NASA COM ready: ...`. The log contains `[USBCOM] register callback rc=0` when registration succeeds, and `[COM] first rx <n> byte (cb=... len=... read=...)` on the first received data.
- Firmware logs still go to the log port as before; they are not mixed into the AT port.
- With USB plugged in, the module does not sleep (section 11), so commands can always be typed.

### Viewing logs over the USB COM port (`debug,1`)

| Command | Effect | Reply |
|---|---|---|
| `debug,1` | Copy every log line (`HAL_LOG`) to the USB COM port, each line ending with CR LF | `debug usb: bat` (plus ` (chua cam USB)` if USB is not plugged in) |
| `debug,0` | Turn off | `debug usb: tat` |
| `debug` | Report status only | same as above |

- Can be typed on the USB COM port, over SMS, or from the Server. Not saved: a reboot turns it off, so boot logs (before the `com_cmd` task runs) can still only be viewed on the log port.
- Logs still go to the log port as before; the USB port only receives an extra copy.
- Log lines go into a 4 KB ring buffer; the `usb_log` task (priority 100, created on the first `debug,1`) writes them to USB. If the PC has not opened the port or reads slowly, only this task waits; other tasks are not slowed. If the ring is full, new lines are dropped and `[USBLOG] lost <n> lines` is printed when writing resumes.
- Typed commands and logs share one port, so they can interleave on screen. Commands are still received correctly.

### Command table

| Code | Function | Set / execute (`na`) | Default / range | Reply (example) |
|---|---|---|---|---|
| 1 | Server IP / hostname and port | `na,1,<host>,<port>` | `103.57.209.16`, 2590; port 1–65535 | `sa,1 ip/port: 103.57.209.16 / 2590` |
| 2 | DOUT output (relay) | `na,2,<1\|on\|0\|off>` | off | `sa,2 dieu khien ra: bat` |
| 3 | GNSS constellation | `na,3,<1\|2\|3>`: 1 GPS+BeiDou+QZSS, 2 BeiDou, 3 GPS+QZSS | 1 | `sa,3 che do ve tinh: 1 GPS+BDS+QZSS (dang chay: 1)` |
| 4 | Position send period while moving / while stopped (seconds) | `na,4,<moving>,<stopped>` | 10 / 300; 5–3600 | `sa,4 tan suat truyen: 10/300` |
| 8 | How ACC is determined | `na,8,<0\|1\|2>`: 0 by speed (no wire), 1 by ACC wire, 2 wire + speed | 1 | `sa,8 co dau day ACC` |
| 9 | Reboot | `na,9` | | Reply `reset ok`, reset after 5 seconds |
| 10 | Speed threshold treated as moving (km/h) | `na,10,<km/h>` | 3; 0–200 | `sa,10 nguong van toc: 3 km/h` |
| 11 | Silent mode (LEDs off) | `na,11,<0\|1>` | 0 | `sa,11 trang thai im lang: tat` |
| 12 | Replay all data in backup | `na,12,<from>,<to>` (currently ignores the two time bounds and replays everything) | | `bat dau truyen lai du lieu cu` |
| 14 | Driver login / logout (toggle) | `na,14` | | `na`: `sa,14 dang nhap lai xe: <name> / <GPLX>`; `sa`: `sa,14 trang thai lai xe: <name> / <GPLX> / login` |
| 17, 18 | Owner phone numbers 1, 2 | `na,17,<number>` | empty; max 19 characters | `sa,17 so dien thoai 1: 0912345678` |
| 25 | Driver name and license number (GPLX) | `na,25,<name>,<GPLX>` (changing person auto-logs out the old driver and logs in the new one) | | `sa,25 lai xe: <name> / <GPLX> / login` |
| 26 | Park/stop confirmation time (seconds) | `na,26,<seconds>` | 60; 0–900 | `sa,26 thoi gian ghi nhan dung/do: 60 giay` |
| 27 | Current position (read-only) | | | See below |
| 29 | Device information (read-only) | | | See below |
| 32 | Scheduled auto-reset | `na,32,<enable>,<hour>`: enable > 0 resets every day at `<hour>`:00 on the device clock; 0 = off | 0, 0; hour 0–23 | `sa,32 lich reset lai thiet bi: 1,3` |
| 33 | Firmware update / read version | `na,33,<URL>` (section 8) | | `sa,33 firmware: <FW code>` (plus `(dang update)` while running) |
| 34 | Clear backup | `na,34` | | `dang xoa du lieu hanh trinh` |
| 35 | Clear backup and reset the odometer | `na,35` | | `dang xoa tat ca du lieu` |
| 37 | Send SMS from the device SIM (check number / top-up) | `na,37,<recipient>,<content>` | | Replies with the content that was sent |
| 40 | Lock / unlock configuration | `na,40,<close\|open>` | unlocked | `sa,40 thiet bi da mo khoa cau hinh` |
| 41 | Factory reset (clear configuration on flash and EFS) | `na,41` | | `khoi phuc cai dat mac dinh ban dau` |
| 42 | Deep sleep to save the battery (section 11) | `na,42,<0\|1>[,<wait minutes>[,<periodic wake minutes>]]` | on, wait 30 minutes (1–1440), periodic wake 360 minutes (5–1440, 0 = off) | `sa,42 ngu sau: bat, cho 30 phut, thuc dinh ky 360 phut, thuc khi ACC bat / rung, dang thuc, acquy 12.6V` |
| 43 | Accelerometer: wake on shake / tilt, sensitivity, sensor on / off; `sa,43` returns configuration and sensor health (section 12) | `na,43,<0\|1>[,<+mg>[,<interrupt count>[,<window seconds>]]]`, `na,43,<off\|on>` | sensor on; shake wake on, 150 mg, 3 interrupts / 60 s | `sa,43 rung: bat, nguong +150mg ...; cam bien: OK, ...` |

The old command 44 (`na,44`, `sa,44`) was merged into command 43 and is no longer accepted (replies `ERROR ma lenh khong ho tro`).

Old commands still accepted: `reset` or `reset#` (replies `OK` then resets immediately), `update,<URL>` (same as `na,33`).

### Command 27: current position

```text
sa,27 https://maps.google.com/maps?q=N%2010%2048.757780%20E%20106%2040.054320#OK
```

Coordinates are degrees + minutes. The suffix after `#` indicates the position source:

| Suffix | Source |
|---|---|
| `#OK` | GNSS currently has a fix (fresh sample within `GPS_FIX_STALE_SEC` = 5 seconds) |
| `#LBS<n>m` | GPS lost; position from the cell tower (LBS) with accuracy `n` meters |
| `#LAST` | GPS lost; last good position (stored in EFS, survives reboot) |
| `sa,27 NO FIX` | Never had a position |

### Command 29: device information

```text
<name> <IMEI> <ICCID> GSM: <CSQ> GPS: <satellite count> <host> <port> <da ket noi|chua ket noi> <ACC> FL:<0|1> BK:<F|E><slot count> ERR:<n> SIM:<0|1>
```

| Field | Meaning |
|---|---|
| `GSM` | Signal strength (CSQ 0–31) |
| `GPS` | Satellite count, 0 while fix is lost |
| ACC | 1 on, 0 off, -1 pin read error |
| `FL` | Whether the external SPI flash was detected |
| `BK` | Backup storage (`F` flash, `E` EFS) and number of slots waiting to be replayed |
| `ERR` | Flash write error count since boot |
| `SIM` | SIM ready |

### Command 43: accelerometer

```text
sa,43                                              shake / tilt wake configuration + sensor health
na,43,<0|1>[,<+mg>[,<interrupt count>[,<window seconds>]]]   disable / enable shake / tilt wake, sensitivity (section 12)
na,43,off                                          fully disable the sensor (save configuration, key aoff)
na,43,on                                           re-enable (re-init + self-test)
```

`off` / `on` are case-insensitive. Every `na,43` form replies the same as `sa,43`:

```text
sa,43 rung: bat, nguong +150mg (nap 156mg 3truc), 3 ngat/60s, nghieng 8do; cam bien: OK, addr 0x1E, x=-455 y=661 z=-555 |g|=975mg, self-test PASS (-177,-183,470), loi 0 lan (cuoi: OK), khoi tao lai 0
```

| Field | Meaning |
|---|---|
| `rung` | Wake on shake / tilt while asleep: `bat` / `tat`; `(khong INT1)` if the sensor or interrupt pin is missing |
| `nguong` / `nap` | Configured delta, the value actually loaded last time, and the mode (`3truc`, `abs`, `-` = not loaded) |
| `ngat/s` | Number of interrupts required in the window to wake |
| `nghieng` | Tilt threshold `MOTION_TILT_DEG` |
| `cam bien` | Health (table below; `dang bat lai` immediately after `na,43,on`), I2C address, X/Y/Z and \|g\| from the last check, last self-test (at boot or after re-init), fault count, last error, re-init count. While asleep, `(dang ngu, khong kiem tra)` is appended |

The reply is longer than 160 characters, so over SMS it may be split or truncated depending on the carrier.

Health is one of: `OK`, `TAT` (disabled with `na,43,off`), `khong co cam bien`, `loi I2C`, `sai WHO_AM_I`, `mat cau hinh (reset)`, `du lieu dung yen`, `|g| bat thuong`. Self-test: `PASS`, `LECH` (out of range), `LOI` (read error), `chua chay`. How the checks work and what happens when disabled: see section 12.

## 8. Firmware update (command 33)

`na,33,<URL>` replies immediately `dang update firmware`, then `fota_task` runs in the background and reports the result to the command source (SMS or Server).

| Filename at the end of the URL | Type | How it is applied |
|---|---|---|
| `customer_app.bin` | Application | The app downloads it itself (HTTP/HTTPS/FTP), checks CRC, resets so the bootloader can apply it |
| Any other name, for example `system_patch.bin` | System | The SDK downloads a differential package created with `adiff.exe`; at 100% it resets to apply |

Each failure is retried, at most 3 times, 10 seconds apart. On failure the running firmware is left unchanged.

## 9. Blind-spot buffer (backup)

Data that could not be sent lives on external flash and is not lost on reset or power loss.

Flash layout (4 KB sectors):

| Sector | Contents |
|---|---|
| 0, 1 | Device configuration (primary and copy) |
| 2, 3 | Queue header log, 256 slots, two sectors used alternately |
| 4 onward | Record ring: 65,408 slots, 128 bytes each |

How it works:

- Each slot holds data, a sequence number, and CRC32. A slot that fails CRC is skipped during replay and is not sent to the Server.
- The header is only a checkpoint, saved after every 16 records and after every replay pass. At boot, the device scans forward from the checkpoint by sequence number to pick up records written after it.
- Before writing, the slot is checked to be empty; after writing, it is read back and compared. A bad slot is skipped and the record is written to the next slot.
- Only position messages are stored. Messages 5 and 6 are currently not stored. The code still has the ability to store them as 92-byte fragments in the same ring (`Backup_PushText`), and can still replay leftover fragments on flash from an earlier firmware.
- When the ring is full, the oldest sector (32 slots) is erased so writing can continue.
- If the header is lost on both sectors, the queue is rebuilt by scanning the slots.

### Storage capacity

Each position message occupies 1 slot. The store period while offline is the same as the live send period: 10 seconds when ACC is on (2 seconds in a turn), 300 seconds when ACC is off.

| Offline situation | Slots / minute | Time until full |
|---|---|---|
| Vehicle moving continuously, ACC on | about 6 | about 7.5 days |
| Vehicle parked, ACC off | 0.2 | more than 200 days |
| One day with 10 hours moving + 14 hours parked | about 3,770 slots/day | about 17 days |

Frequent turns increase the slot count while moving. When full, the newest data is always kept; the oldest is overwritten one 32-slot sector at a time.

If external flash cannot be initialized, the device temporarily stores to file `C:/rv26_bak.dat` inside the module, at most 2,000 slots (about 5.5 hours of driving or nearly 7 days parked); the header is saved after every record.

Quick check with `sa,29`; the end of the reply contains `FL:1 BK:F12 ERR:0`:

| Field | Meaning |
|---|---|
| `FL` | Whether external flash was detected (1 / 0) |
| `BK` | Storage (`F` = flash, `E` = file) and number of slots waiting to be replayed |
| `ERR` | Flash write error count since boot |

Unsent data in the old firmware format (before the CRC version) is dropped on upgrade.

## 10. Self-recovery

| Condition | Action |
|---|---|
| `nasa_reporter` does not complete a loop for 180 seconds | `gpio_status` resets the device |
| Server connection lost continuously for 15 minutes (sleep time not counted) | Reset the device |
| `gpio_status` (or the whole application) hangs, or `gnss_task` does not complete a loop for 120 seconds | 16-second hardware watchdog resets the module (enabled after initialization finishes) |
| No GNSS line received for 60 seconds | Power-cycle GNSS |
| No bytes received from the Server for 10 minutes | Disconnect, reconnect, log in again |
| `abort()` is called | Reset the device |
| Scheduled reset time (command 32) | Reset the device |
| SIM not ready on 2 consecutive polls (every 5 seconds), lasting more than 30 seconds | Cycle the radio (CFUN 0/1) every 60 seconds so the module re-reads the SIM slot |
| SIM ready again, or ICCID changed | Reconfigure SMS, disconnect, and log in to the Server again with the new ICCID |

## 11. Deep sleep to save the vehicle battery

The code is in `SleepPoll()` / `SleepDeepStep()` in [app_nasa.c](app/app_nasa.c); constants are in [app_config.h](app/app_config.h) (groups `SLEEP_*`, `MOTION_WAKE_*`).

### Conditions to enter sleep

All of the following must hold continuously for the whole wait time:

| Condition | Notes |
|---|---|
| Sleep mode is enabled, device is enabled | Command 42, command `en` |
| ACC wire is trusted | `accMode` 1, or 2 and the ACC wire has reported ON at least once since boot. A vehicle with no ACC wiring (`accMode` 0) never sleeps |
| ACC off, GPS does not report the vehicle moving | Mode 2 also considers GPS speed |
| No FOTA in progress | |
| Wait time elapsed | Default 30 minutes (`SLEEP_DELAY_SEC_DEFAULT`). If the battery is below 11.0 V on three consecutive readings, the wait is only 60 seconds |
| 120 seconds have passed since the last SMS, command, or wake | `SLEEP_EVENT_HOLD_SEC` |
| If a Server session is active, the blind-spot buffer must be fully replayed | |

### While asleep (deep sleep)

On entering sleep, the device sends a final `!NASA,2` position (if there is no Server, it stores a blind-spot record), disconnects the Server, turns the radio off (CFUN=4, SIM still powered), and turns GNSS off. After that every task stops; only the ACC pin and the accelerometer are still read.

| Component | State |
|---|---|
| Radio / Server | Off (CFUN=4), socket closed. SMS and Server commands cannot be received |
| GNSS | Off; GPS data keeps the last values |
| Module | System sleep allowed (`sAPI_SystemSleepSet`). **The module does not sleep while USB is plugged in** |
| LEDs | All 3 off |
| LIS3DSH | Load the shake-detect program onto INT1 and store the gravity vector as the tilt reference (section 12) |
| Messages | Nothing is sent until wake, except a periodic wake (default every 6 hours from sleep entry, command 42): turn radio + GNSS on, log in, send 1 `!NASA,2` (and replay the blind-spot buffer if any), then sleep again immediately. If it cannot connect within 180 s (`SLEEP_PERIODIC_AWAKE_MAX_SEC`), store the position in the blind-spot buffer and sleep again. If ACC turns on, the vehicle moves, FOTA starts, or an SMS / Server command arrives during a periodic wake, the device stays fully awake. `na,42,1,30,0` disables periodic wake |
| `nasa_reporter` | Every 8 seconds (`SLEEP_POLL_SEC`): feed the software and hardware watchdogs, read the ACC pin, INT1 interrupt, and tilt angle (4 samples, about 160 ms). Does nothing else |
| `gpio_status` | Wait at most 60 seconds per wait (`SLEEP_IDLE_TASK_SEC`); only watches for a hung `nasa_reporter` |
| `gnss_task`, `SmsRecvTask`, `agps_task`, `ntp_sync` | Wait 60 seconds per wait; `SmsRecvTask` does not poll the SIM |

### Wake conditions

Only ACC and the accelerometer wake the device:

| Source | How it is detected |
|---|---|
| ACC on | `nasa_reporter` reads the ACC pin every 8 seconds; if it sees the on level it reads again after 100 ms and then wakes. A falling-edge interrupt on the ACC pin only wakes earlier; if the pin still reports off, it is treated as a false interrupt, logged, and sleep resumes |
| Shake / towed / carried | LIS3DSH reports 3 interrupts within 60 seconds (default, adjustable with command 43). A single shake (door slam, another vehicle passing) is not enough |
| Tilted (lifted onto a tow truck, gently dragged) | Gravity vector differs by more than 8° (`MOTION_TILT_DEG`, 0 = off) from sleep entry, and still differs when read again after 1 second. Follows the shake-wake enable (command 43) |

On wake: turn the radio on (CFUN=1), turn GNSS on, wake `gpio_status`, then activate PDP, connect, log in, and send `!NASA,2` immediately. A wake caused by shake or tilt must wait the full delay again (30 minutes) before sleeping, so a moved vehicle can still be detected (next section).

### Vehicle movement with ACC off

When the ACC wire reports off, the GPS moving/stopped filter treats the vehicle as stationary regardless of speed. `NoAccMovePoll()` in [app_nasa.c](app/app_nasa.c) handles the case where the vehicle is pushed, towed, or carried with the engine off (runs every loop while awake, including during the 30-minute wait before sleep):

| Step | Condition |
|---|---|
| Park location | First real GNSS fix while stationary after ACC off; if none yet, temporarily use the last saved GNSS position |
| Start | GPS speed (real fix) > command-10 threshold continuously for 10 seconds (`NOACC_MOVE_CONFIRM_SEC`) and distance from the park location ≥ 50 m (`NOACC_MOVE_MIN_DIST_M`). If the park location is unknown, 30 continuous seconds are required |
| While being moved | Send `!NASA,2` immediately (ACC bit = 0, speed > 0), send period as when moving, do not sleep; warning SMS to owner numbers 1 and 2 (commands 17, 18), at least 30 minutes apart (`NOACC_MOVE_SMS_*`) |
| End | Stationary (or fix lost) for 300 seconds (`NOACC_MOVE_END_SEC`), or ACC on |

SMS: `CANH BAO <plate>: xe di chuyen khi tat may, 12km/h, cach cho do 80m https://maps.google.com/maps?q=<lat>,<lon>`. Disable the whole feature with `NOACC_MOVE_ENABLE 0`, or disable only SMS with `NOACC_MOVE_SMS_ENABLE 0` in [app_config.h](app/app_config.h). `sa,42` reports `dang thuc (xe di chuyen khi tat ACC)` while in this state.

### Command 42

```text
na,42,<0|1>[,<wait minutes>[,<periodic wake minutes>]]     example: na,42,1,30,360
na,42,1,30,0                                         disable periodic wake
sa,42
```

Reply: `sa,42 ngu sau: bat, cho 30 phut, thuc dinh ky 360 phut, thuc khi ACC bat / rung, dang thuc, acquy 12.7V` (`thuc dinh ky tat` when disabled, `dang thuc dinh ky` during a periodic wake). Periodic wake interval is 5–1440 minutes, default 360 minutes (6 hours), stored under key `slpp`; the old key `slpw` is ignored so a device that upgrades firmware receives the 6-hour default.

### Logs and current measurement

| Log | Meaning |
|---|---|
| `[SLEEP] ACC off & still: sleep after 1800s` | Wait timer started |
| `[SLEEP] enter: ...` | Entering sleep |
| `[SLEEP] USB connected: module stays in full power ...` | USB is plugged in; the module will not actually sleep |
| `[SLEEP] system sleep enable ret=0 (now=1, usb=0)` | System sleep flag and USB state |
| `[SLEEP] asleep 600s: sleep flag=1 usb=0 V=12.6 tilt=0.4 deg` | Every 10 minutes while asleep (`SLEEP_STATUS_LOG_SEC`) |
| `[SLEEP] motion #1/3 in 60s window (OUTS=0x..)` | One shake interrupt |
| `[SLEEP] tilt armed: g=(..) wake if > 8 deg` | Tilt reference stored at sleep entry |
| `[SLEEP] tilt 9.5 / 9.8 deg > 8 deg: ...` | Tilted, about to wake (`... -> transient, ignore` if the re-read is no longer tilted) |
| `[NOACC] start: ACC off but 12.0km/h for 10s, 80m from park (fix) ...` | Vehicle moved with ACC off; `[NOACC] SMS to ...`, `[NOACC] end: ...` |
| `[SLEEP] ACC interrupt but pin 37 high (ACC off) -> ignore` | False ACC interrupt, sleep resumes |
| `[SLEEP] exit: <reason> after ...s asleep` | Wake: `ACC interrupt`, `ACC pin`, `motion`, `tilt`, `sleep disabled`... |
| `[NET] CFUN=4 OK` / `[NET] CFUN=1 OK` | Radio off / on when entering / leaving sleep |

When measuring sleep current, **unplug USB**, because USB logging keeps the module awake. Measurement on the board on 03/11/2026 at 12 V: 0.09 A awake with USB plugged in, 0.06 A asleep. 0.06 A is still much higher than a truly sleeping module (a few mA). It has not yet been separated how much belongs to the module versus other circuits on the board (power, RS232, GPS antenna); VBAT pin current needs to be measured separately.

## 12. LIS3DSH accelerometer

Driver: [drv_lis3dsh.c](app/drv_lis3dsh.c), bus via [hal/hal_i2c.h](hal/hal_i2c.h). If the sensor is absent or initialization fails, the firmware runs as before, only without shake wake.

### Wiring

| Signal | Connection | Notes |
|---|---|---|
| SCL / SDA | I2C channel 0 (CI2C, module pins 38 / 37) | 400 kHz, pulled up to Vdd_IO |
| CS | Vdd_IO | Select I2C interface |
| SEL / SDO | GND | 7-bit address `0x1E` (the driver still tries `0x1D` for other boards) |
| INT1 | pad 12 (GPIO_14, pin 36) | Motion interrupt, active low, latched |
| Vdd_IO | Same I/O level as the module (1.8 V) | |

### Configuration

| Register | Value | Meaning |
|---|---|---|
| CTRL_REG4 `0x20` | `0x4F` | ODR 25 Hz, BDU, enable X/Y/Z |
| CTRL_REG5 `0x24` | `0xC0` | ±2 g (0.06 mg/LSB), 50 Hz anti-alias filter |
| CTRL_REG6 `0x25` | `0x10` | Auto-increment address on multi-byte reads |

Startup sequence:
1. Read `WHO_AM_I` (`0x0F`); it must be `0x3F`.
2. Soft reset, write configuration, read CTRL_REG4 back to verify.
3. Run self-test: temporarily switch to 100 Hz, compare the average of 10 samples with self-test on versus off.

The datasheet only gives typical values (X/Y about 140 mg, Z about 590 mg), so self-test only logs `PASS` / `OUT OF RANGE` and does not block operation.

### Motion detection while asleep

On entering sleep, `LIS3DSH_MotionArm()` loads the state machine. The program is the same: `STx_1 = 0x05` (any axis exceeds THRS1), `STx_2 = 0x11` (raise interrupt then restart), MASK = ±X ±Y ±Z, latched interrupt on INT1, threshold unit 15.6 mg/LSB. There are two modes:

| Mode | State machine | Comparison | Sensitivity |
|---|---|---|---|
| `3truc` (preferred) | SM2, `SETT2.RADI` + constant shift `CS_X/Y/Z` (`0x13`–`0x15`) = gravity while stationary | \|a − g\| > delta | All 3 axes equally sensitive at 150 mg: detects horizontal push / pull |
| `abs` (fallback) | SM1 | \|a\| > largest axis while stationary + delta | Only the gravity-bearing axis is sensitive; a horizontal axis must exceed about 1.15 g |

The `D_CS` bit meaning and `CS` scale have not been checked against the original documentation, so on every load the driver self-checks 2 steps on the chip (about 200 ms per step, trying both `D_CS` values):

1. `CS = 0`, threshold = half the largest axis: the gravity-bearing axis **must** interrupt (SM2 and INT1 running, comparing data after CS).
2. `CS = g`, same threshold: while stationary it **must not** interrupt (CS sign and scale correct).

If both steps pass, the real threshold is loaded; otherwise it falls back to `abs` and logs. `sa,43` reports the mode of the last load.

- `SleepPoll` reads `OUTS2` (`0x7F`; `abs` mode uses `OUTS1` `0x5F`) to clear the interrupt and count. If the INT1 pin cannot wake the module, the firmware still reads the pin level every sleep loop (8 seconds). If loading fails, INT1 is not read (to avoid a false wake because the pin sits low); only ACC and tilt remain.
- Each sleep loop also reads the gravity vector (`LIS3DSH_ReadGravity`) against the sleep-entry reference to detect tilt (section 11).
- On a full wake the state machine is turned off (`LIS3DSH_MotionDisarm()`).

Needs checking on the board: log `[LIS3DSH] SM2 check ...` and `motion armed DELTA` at sleep entry; a light horizontal push on the vehicle body (not only a tap from above) must show `[SLEEP] motion #1/3`.

### Turn confirmation (higher position send rate)

When the vehicle is awake and moving at 3 km/h or more, `TurnPoll()` in [app_nasa.c](app/app_nasa.c) runs every `nasa_reporter` loop (about 1 second):

1. Read the average of samples in the sensor FIFO (about 25 samples / 1 second) to filter road vibration.
2. Estimate the gravity vector with a low-pass filter: fast when the vehicle is stopped, very slow when moving (60-second constant), frozen while turning. This avoids needing to know the sensor mounting orientation.
3. Horizontal acceleration = the component perpendicular to gravity, so vertical bumps are removed. Then subtract longitudinal acceleration computed from GPS speed change (accel / brake); the remainder is lateral acceleration.
4. If lateral acceleration is greater than longitudinal acceleration and exceeds the threshold continuously for 2 seconds, a turn is recognized. The exit threshold is 30% lower than the entry threshold, and the vehicle must stay below the threshold for 2 seconds before the normal period is restored.

| Level | Lateral acceleration | Example at 40 km/h | Send period |
|---|---|---|---|
| Turn | ≥ 120 mg (`ACCEL_TURN_MG`) | about 6°/s yaw | Moving period × 0.5 (same as the ≥15° rule) |
| Sharp turn | ≥ 250 mg (`ACCEL_TURN_SHARP_MG`) | about 12°/s yaw | 2 seconds (same as the ≥30° rule) |

The GPS-heading rule is unchanged; the actual period is the shorter of the two methods. The sensor signals as soon as the vehicle starts turning, while GPS heading must change by 15° / 30° relative to the previous message before it takes effect. Disable with `ACCEL_TURN_ENABLE 0` in [app_config.h](app/app_config.h).

The FIFO turns itself off during self-test and when loading the shake-detect program at sleep entry; the next read turns it back on.

### Adjusting sensitivity (command 43)

```text
na,43,<0|1>[,<+mg>[,<interrupt count>[,<window seconds>]]]   example: na,43,1,150,3,60
sa,43
```

Full command-43 syntax (including sensor on / off) and replies: see section 7.

| Parameter | Default | Range | Effect |
|---|---|---|---|
| `0` / `1` | 1 | | Disable / enable shake wake |
| `+mg` | 150 | 30–900 | `3truc` mode: delta on each axis versus stationary; `abs` mode: versus the largest axis. Smaller = more sensitive |
| Interrupt count | 3 | 1–20 | How many interrupts are required to wake. Larger = fewer false wakes |
| Window | 60 s | 10–600 | Interrupts must fall inside this interval |

Each sleep loop can count at most one interrupt per 8-second cycle (`SLEEP_POLL_SEC`), so with 3 interrupts / 60 seconds the vehicle must shake continuously for about 16–24 seconds.

#### Meaning of `+mg`

mg is milli-g (1 g = 9.81 m/s², gravitational acceleration), so 150 mg = 0.15 g ≈ 1.5 m/s². In `3truc` mode, each time acceleration on any axis (X, Y, or Z) differs by more than 150 mg from the stationary value, the sensor reports **one interrupt**. One interrupt is not enough to wake; the required count must be reached inside the window (default 3 interrupts / 60 seconds). A single door slam therefore does not wake the device.

The on-chip threshold steps by 15.6 mg, so the configured value is rounded. `sa,43` shows the actual value under `nap`.

| | Configured | Actually loaded into the chip |
|---|---|---|
| Min | 30 mg | 31 mg (2 steps) |
| Default | 150 mg | 156 mg (10 steps) |
| Max | 900 mg | 906 mg (58 steps) |

- Sending `na,43` outside 30–900 clamps to the nearest bound; a saved configuration outside the range falls back to 150.
- Max 900: the threshold register is at most 127 steps ≈ 1984 mg. `abs` mode (fallback) must include gravity (≈ 1000 mg) plus the delta, so the delta can only go to about 980 mg; 900 is the safe level.
- Min 30: lower than that, sensor noise and background vibration easily false-trigger. In real use, set **about 50 mg or higher**: in `3truc` mode, subtracted gravity is also rounded to 15.6 mg steps (error up to ±8 mg), plus thermal drift, so 30 mg can self-interrupt while the vehicle is stationary.
- In `abs` mode, 150 mg is the extra amount above the gravity-bearing axis; the two horizontal axes must exceed about 1.15 g, so horizontal push / pull is almost never detected.

The acceleration levels below are estimates only and need real measurement on the vehicle:

| Situation | Estimated acceleration |
|---|---|
| Pushing the vehicle, gentle towing | about 50–150 mg |
| Person entering, door slam | about 100–300 mg, very short |
| Road bumps while being towed | about 200 mg or more |

| `+mg` | Use when |
|---|---|
| 60–100 | Need sensitivity, catch light push / pull; more false wakes |
| 150 (default) | Balance of sensitivity and false wakes |
| ≥ 300 | Vehicle parked on a busy road, often shaken |

The sensor samples 25 times per second (40 ms per sample), so a very short tap can be missed.

How to tune (watch logs on the debug port; unplug USB so the module actually sleeps):
1. Make the device sleep early for testing: `na,42,1,1` (sleep after 1 minute with ACC off and stationary). After testing, restore `na,42,1,30`.
2. While asleep, try: door slam, person entering, tap the body, push or tow the vehicle. Each interrupt produces a `[SLEEP] motion #n/3 ...` line; when the count is reached, `[SLEEP] exit: motion`.
3. If a light shake (door slam) produces many interrupts, increase `+mg` or the interrupt count; if towing produces few interrupts, decrease `+mg`.

Values are stored in configuration (keys `mwoff`, `mdel`, `mev`, `mwin`).

### Runtime checks and on / off (`sa,43`, `na,43,off` / `on`)

While the device is awake, `AccelHealthPoll()` in [app_nasa.c](app/app_nasa.c) checks the sensor every 30 seconds (`ACCEL_HEALTH_SEC`, 0 = off):

| Check | Treated as failed when |
|---|---|
| `WHO_AM_I` reads as `0x3F` | I2C error or wrong ID 3 times in a row (`ACCEL_FAIL_MAX`) |
| CTRL_REG4 still matches configuration | Wrong on the first check: the chip reset itself (usually from a voltage dip) |
| Raw X/Y/Z change between reads | Identical 10 times in a row (`ACCEL_STUCK_MAX`), about 5 minutes |
| \|g\| in the 400–1800 mg range (`ACCEL_G_MIN_MG` / `ACCEL_G_MAX_MG`) | Outside the range 5 times in a row (`ACCEL_BAD_G_MAX`) |

On failure: re-init the sensor, run self-test, re-enable INT1 wake. If the sensor is absent, re-init is retried every 5 minutes (`ACCEL_REINIT_SEC`). No checks while asleep. See results with `sa,43`.

`na,43,off` fully disables the sensor: soft reset to the chip power-down mode, saved in configuration (key `aoff`), so it stays off after reboot. When disabled there is no shake wake (only the ACC wire wakes while asleep), no turn confirmation, no `[ACCEL]` logs, and no periodic checks. `na,43,on` re-inits and runs self-test. Command syntax and replies: see section 7.

### Logs

| Log | Meaning |
|---|---|
| `[LIS3DSH] OK addr=0x1E ch=0 CTRL4=0x4F` | Initialization complete |
| `[LIS3DSH] self-test PASS: dX=-174 dY=-181 dZ=464 mg` | Self-test result |
| `[ACCEL] x=-700 y=323 z=619 mg` | While awake, every 10 seconds (`ACCEL_LOG_SEC`, 0 = off), to check mounting |
| `[LIS3DSH] SM2 check SETT2=0x19: CS=0 fired=1 (need 1), CS=g fired=0 (need 0)` | `3truc` self-check |
| `[LIS3DSH] motion armed DELTA: g=(-700,323,619) CS=(-45,21,40) thr=10 (+-156 mg all axes)` | `3truc` loaded at sleep entry |
| `[LIS3DSH] motion armed ABS: g=(..) thr=54 (843 mg, gravity axis only)` | Self-check failed, fell back to `abs` |
| `[TURN] turn: lat=150mg long=20mg v=42km/h yaw~7deg/s -> period 5s` | Turn started (`turn` / `sharp`) and new send period |
| `[TURN] end: ... -> period 10s` | Turn ended, normal period restored |
| `[ACCEL/HEALTH] I2C error (WHO_AM_I=-1) 1/3` | One failed check, threshold not yet reached |
| `[ACCEL/HEALTH] FAULT #1: loi I2C -> re-init` | Fault detected, re-init |
| `[ACCEL/HEALTH] re-init OK (#1)` / `re-init failed, retry in 300s` | Re-init result |
| `[ACCEL/HEALTH] self-test (re-init) PASS: ...` | Self-test after re-init |
| `[ACCEL] disabled by cmd 43 off -> power down OK` | Sensor disabled (`na,43,off`) |
| `[LIS3DSH] disabled (na,43,off) -> power down OK` | Boot with the sensor disabled |
| `[ACCEL] enabled by cmd 43 on -> init` | Re-enabled (`na,43,on`) |

## 13. Hardware

| Signal | Pad | Notes |
|---|---|---|
| Network LED (LED_NET) | 74 (GPIO_03, pin 7) | Blinks when logged in to the Server, solid when there is signal, off when there is no signal |
| Power LED (LED_MEM) | 32 (GPIO_01, pin 5) | Backup memory status: solid = internal memory (EFS file), blink = external memory (SPI flash), off = both failed |
| GNSS LED (LED_GPS) | 80 (GPIO_00, pin 4) | Blinks when there are 5 or more satellites |
| DOUT | 77 (GPIO_08, pin 48) | Relay, through open-collector Q4 to J2 pin 4 |
| ACC_IN | 28 (GPIO_09, pin 52) | Low = ACC on; falling-edge interrupt wakes from sleep |
| Flash CS | 17 (GPIO_35/SSP0_CS, pin 12) | Wired directly to CS#: GPIO low = select flash (`FLASH_SPI_CS_ACTIVE_LEVEL`); the driver tries the opposite level if it cannot read the chip ID |
| LIS3DSH INT1 | 12 (GPIO_14, pin 36) | Motion interrupt, wakes from sleep |
| LIS3DSH I2C | CI2C channel 0 (pin 37 SDA, 38 SCL) | Section 12 |
| ADC2 | — | Battery voltage through a 220k / 10k divider (x23, max ~27.6 V) |

The 8 MB external flash (W25Q64JV on the board, ID `EF 40 17`) is on the module SPI bus at pins 11, 13, 14, through a 1.8 V ↔ 3.3 V level shifter (TC7MPB9307FT).

- On the software side this is **SPI channel 0**, mode 0, 812 kHz (`FLASH_SPI_INDEX` in [app_config.h](app/app_config.h)). Channel 1 cannot read the flash.
- If the default channel does not return a valid chip ID, the driver tries the remaining channels and prints the result to the log (`[EN25/Flash] Flash Init OK! ... spi=N`).

## 14. Build and flash

Build the MANV variant from the repo root, in `cmd` or PowerShell (the Makefile uses Windows commands and does not run in Git Bash):

```bash
.\GNUmake.exe A7677S_MANV_1606_V702_OPENSDK
```

Results are in `out/A7677S_MANV_1606_V702_OPENSDK/`:

- `customer_app.bin`: file used for application FOTA.
- `burn.zip`: cable-flash package for the aboot tool; keep a copy for each release because the `system.img` inside is needed to create a system FOTA package.

The `out/` directory is not committed to git (see `.gitignore`). On release, copy `customer_app.bin` and `burn.zip` to separate storage, named by firmware version.

The SDK demo (`sc_demo/`) is disabled with `# CONFIG_HAS_DEMO is not set` in `config/.config` (the default in `config/Kconfig` is also `n`), so it is not built or linked into the firmware.


## 15. Upgrading the SIMCom SDK

### Project parts versus SDK parts

| Directory / file | Belongs to | When upgrading the SDK |
|---|---|---|
| `app/` | Project: business logic, peripheral drivers, source list [app_sources.cmake](app/app_sources.cmake) | Keep as-is |
| `hal/` | Project: HAL interface | Keep as-is |
| `port/simcom_a7677s/` | Project: the only part that calls the SDK (`port_*.c`, [board_pins.h](port/simcom_a7677s/board_pins.h), [SDK_API_LIST.md](port/simcom_a7677s/SDK_API_LIST.md)) | Edit only when the SDK API changes |
| `kernel/`, `sc_lib/`, `sc_lib_v2/`, `sc_demo/`, `sc_demo_v2/`, `examples/`, `public_libs/`, `old_fw_demo/`, `tools/`, `config/`, `CMakeLists.txt`, `Makefile`, `old_fw_Makefile`, `GNUmake.exe` | SDK | Replace with the new package, then re-apply the edits below |

Project edits on SDK files (see with `git diff` after copying the new SDK). Currently applied to SDK 11/2024 (which includes the `..._ENORLFSV2` variant):

1. `CMakeLists.txt`: replace the SDK `SET(app_src main.c)` with
   ```cmake
   # NASA Tracking: replaces the SDK SET(app_src main.c)
   INCLUDE(${CMAKE_SOURCE_DIR}/app/app_sources.cmake)
   ```
   and remove the two lines that add the sample `user_source` library (`add_subdirectory(./user_source user_source)`, `target_link_libraries(userspace PRIVATE user_source)`).
2. `makeDepend.mak`: change `user_source/CMakeLists.txt` to `app/app_sources.cmake` (so editing the source list re-runs cmake).

The older SDK (07/2024) is different: `CMakeLists.txt` has an `if(CONFIG_SIMCOM_PROTOCOL_V1)` branch with `SET(app_src sc_application.c)`, and the demo must be disabled with `# CONFIG_HAS_DEMO is not set` in `config/.config` + `default n` in `config/Kconfig`. SDK 11/2024 no longer includes `sc_demo/` in the build, so those two files do not need edits. The `-DUSE_LWIP_ERRNO` flag that the old `CMakeLists.txt` added itself now lives in [app_sources.cmake](app/app_sources.cmake).

The SDK ships sample applications in the repo root (`main.c`, `user_source/`; older package: `sc_application.c`, `sc_main.c`, `simcom_application.c`). The project does not use them (the entry point is [port_entry.c](port/simcom_a7677s/port_entry.c)), so delete them after copying.

Issues seen with SDK 11/2024:

- The new `simcom_api.h` only includes some headers (tcpip, simcard, rtc, loc, fota… were dropped). [port_sdk.h](port/simcom_a7677s/port_sdk.h) therefore includes each needed header explicitly; if a later SDK trims further, add includes there.
- The new `Makefile` deletes `config/<module>_linkscript.ld` and regenerates it with `tools/script/userspace_linkscript_generator.py` when `kernel/<module>/kernel_link_define.mak` is newer than the `.ld` file, but the SDK package does not include that script: the build fails and the `.ld` file is lost. Restore the `.ld` from git (`git show HEAD:config/<module>_linkscript.ld > config/<module>_linkscript.ld`) and build again.
- Kernel `A7677S_MANV_1606_V702_OPENSDK_ENORLFSV2` enables `SC_DRIVER_NORFLASH`, `EXT_FLASH_LFSV2_ENABLE`, `EXT_FS_MOUNT_STARTUP`: at boot it mounts the **external NOR flash** as LittleFS v2. The RV26 board uses that same external flash chip (via [drv_en25qh64a.c](app/drv_en25qh64a.c)) for configuration and the blind-spot buffer. Do not flash the ENORLFSV2 kernel onto the device until this conflict is resolved.

**Decision (25/11/2026):** the project continues to use kernel `A7677S_MANV_1606_V702_OPENSDK` (already in SDK 11/2024, unchanged from the previous package) and only takes the new build tools. The `..._ENORLFSV2` directories stay in `kernel/`, `sc_lib/`, and `config/` but are not built / not flashed. Switching to ENORLFSV2 requires stopping direct writes to the external flash and moving configuration + the blind-spot buffer to files on the kernel LittleFS.

### Steps

1. **Prepare.** Create a new branch. Save `customer_app.bin`, `burn.zip`, and the boot log of the running build for comparison.
2. **Copy the new SDK** over the repo root, except `app/`, `hal/`, `port/`, documentation (`*.md`), `.gitignore`, `.gitattributes`. Delete the sample files in the root listed above.
3. **Re-apply the edits.** Check that `git diff -- CMakeLists.txt makeDepend.mak config/` differs from the new SDK only at those spots (any remaining differences are changes in the new SDK itself and should be read).
4. **Compare APIs.** For each function, type, and constant in [SDK_API_LIST.md](port/simcom_a7677s/SDK_API_LIST.md), compare old and new headers:
   ```bash
   git diff --stat -- sc_lib/
   git diff -- sc_lib/A7677S_MANV_1606_V702_OPENSDK/inc/ sc_lib/inc/
   ```
   Watch: `userSpaceEntry_t` and `ApiMapInit` in `api_map.h`; `sAPI_*` parameters and error codes; `SC_URC_*_MASK`, `SC_GNSS_MODE_*` values; `+CGNSSINFO` URC line format (parsed by [app_gps.c](app/app_gps.c)). Edit differences in `port/simcom_a7677s/`, not in `app/` or `hal/`.
5. **Build** (PowerShell): `.\GNUmake.exe A7677S_MANV_1606_V702_OPENSDK`. Compile / link errors may be fixed only in `port/`. After the build, `out/.../lib/` must not contain `libsc_demo.a`.
6. **Compare size** with the old build:
   ```bash
   tools/win32/cross_tool/gcc-arm-none-eabi/bin/arm-none-eabi-size.exe out/A7677S_MANV_1606_V702_OPENSDK/customer_app.elf
   ```
   Application code is unchanged, so the difference should be small; a large difference means the map file should be reviewed.
7. **Test on the board**, flashing `burn.zip` over the cable:
   - Boot log `NASA_TRACKING <version>`, flash `[EN25/Flash] Flash Init OK`, `[LIS3DSH] self-test PASS`.
   - Lines `[GNSS/URC] +CGNSSINFO...`, position and speed updating; AGPS / LBS when GPS is lost.
   - Server login, position messages, Server commands; commands over SMS and the USB COM port, `debug,1`.
   - `sa,42` (ADC voltage), SIM remove / insert, deep sleep and wake by ACC / shake.
   - FOTA command 33 with a new `customer_app.bin`, running on a board that still has the old build: if the kernel changed, the application FOTA package may not run on a device that still has the old kernel; in that case reflash `burn.zip` or do a system FOTA.
8. **Release.** Bump `NASA_FW_CODE` in [app_config.h](app/app_config.h), record the new SDK version in the commit, save `customer_app.bin` and `burn.zip` (section 14).

### Changing module variant or chip

- Another variant in the same family (LANS, LANV, MANS): build with the matching name (`.\GNUmake.exe A7677S_MANS_1606_V702_OPENSDK`), re-check pads in [board_pins.h](port/simcom_a7677s/board_pins.h) and the `sc_lib/<module>/inc` path in step 4.
- A different vendor chip / SDK: create a new `port/<chip>/` following [hal/README.md](hal/README.md) and point `NASA_PORT_DIR` in [app_sources.cmake](app/app_sources.cmake) at it.
