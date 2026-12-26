---
name: Log-driven firmware optimize
overview: "Optimize moving/stopped/message 5–6 logic from code + log 11:18:04 (260724b): na,25/5-1/5-3 OK, missing 5-2 while parked, GPS URC spam ~63%; unify GPS_IsMoving and send 5-2 while the session is active."
todos:
  - id: opt-moving
    content: Unify FilterMovingStatus(CFG thresh) + GPS_IsMoving; Park/Work/IsAccOn share it
    status: completed
  - id: opt-type56
    content: Message 5-2 every 60s while s_workActive (including parked); message 6 confirm/period split clearly
    status: completed
  - id: opt-stack
    content: Static Work/Park frames + Reply mutex (260724b already stopped CMD resets — reinforce further)
    status: completed
  - id: opt-cfg-flash
    content: EN25_IsReady; ST_FLASH_OK correct; defer CFG_Save driverLoggedIn
    status: completed
  - id: opt-log
    content: Rate-limit GPS URC (log 11:18 ~63% is GPS URC)
    status: completed
  - id: opt-build
    content: Bump FW 260724c; verify 5-2 when login+parked, no CMD reset
    status: completed
isProject: false
---

# Optimize program logic (from code + log analysis)

## Log evidence `Log 24-Thg7-26 11;18;04.txt` (FW `v1.0.260724b`)

~4687 lines, vehicle **stationary for the whole session**:

| Observation | Detail |
|----------|----------|
| CMD stack | `na,25` → Flush → `SET code=25` → **5-1** → Reply 13 — **no reset** (unlike the 09:02 log) |
| Message 6 | 6-1 at ~10:30; 6-2 every 60s; driver name changed after `na,25` |
| Message 5-1 | `10:42:59` after `na,25` — OK; message-2 status `263→295` (+`ST_DRIVER`) |
| Message 5-2 | **Missing** for the whole ~15 minute session (vehicle parked, `moving=0`) |
| Message 5-3 | `10:58:00` (~15 minutes after login) — LXLT=15, LXTN=15 — OK |
| GPS URC | **~2968 lines (~63%)** — needs reducing |
| EN25 | Still failing; CFG still logs “SPI Flash & EFS OK” |

```mermaid
sequenceDiagram
  participant S as Server
  participant D as Device
  Note over D: Stationary the whole time speed=0
  D->>S: 6-1 then 6-2 every 60s
  S->>D: na,25 name,GPLX
  D->>S: 5-1 login
  Note over D: Does not send 5-2 because only when moving
  D->>S: 5-3 after 15 minutes stopped
```

**Conclusion from the log:** priority is fixing **5-2 while the session is still open**; CMD stack looks stable in 260724b (still reinforce static frames); reduce URC spam; flash/status should be honest.

## Current logic problems

```mermaid
flowchart TD
  Raw[GNSS_raw_speed]
  Filter["FilterMovingStatus hardcoded 3kmh + 3s/10s + 50m"]
  Snap[speedKph_0_when_stopped]
  Park["Park: speed vs CFG_thresh + parkConfirmSec"]
  Work["Work: speed vs CFG_thresh; 5-2 only when moving"]
  Acc["IsAccOn: ACC / filtered speed"]

  Raw --> Filter --> Snap
  Snap --> Park
  Snap --> Work
  Snap --> Acc
```

| Layer | Logic | Consequence (matches the log) |
|-----|-------|-------------------|
| GPS filter | `speed > 3.0` fixed | Parked → `speedKph=0` |
| Message 6 | Re-check thresh + 60s confirm | 6-1/6-2 run correctly while parked |
| Message 5 | 5-2 only when `moving` | Login by CMD then stay stopped → **no 5-2** |
| Message 5 logout | Stopped ≥ 900s | 5-3 correct after 15 minutes |

## Optimization direction (priority from the log)

### 1. Message 5 — fix immediately from the 11:18 log

In [`app_nasa.c`](app_nasa.c) `NASA_WorkUpdate`:

- **5-2:** every `WORK_PERIODIC_SEC` while `s_workActive` (including `!moving` / stop pending), not only while moving.
- **5-3:** keep after 15 minutes of continuous `!moving` (already verified).
- **5-1 auto:** `!moving→moving` edge via `GPS_IsMoving()`; CMD `na,14`/`na,25` stay as they are.

### 2. One moving/stopped source: `GPS_IsMoving()`

[`app_gps.c`](app_gps.c): thresh = `CFG_GetSpeedThresh()`; export `GPS_IsMoving()`.

[`app_nasa.c`](app_nasa.c): Park/Work/`IsAccOn` mode 0/2 use this flag.

### 3. Message 6 — split confirm / period

- Confirm entering park: `STOPPED_CONFIRM_SEC` (matches GPS).
- 6-2 period: `CFG_GetParkConfirmSec()` (cmd 26, default 60) — remove the hardcoded value.

### 4. Stability / flash / log

- Static Park/Work frames; Reply mutex (protect stack when CMD is heavy).
- `EN25_IsReady`; `ST_FLASH_OK` correct; dirty-save `driverLoggedIn`.
- Rate-limit/disable raw `GPS URC` (cut ~60% of log volume).

### 5. Verify (`v1.0.260724c`)

Scenario like the 11:18 log (parked + `na,25`):

- [ ] 5-1 + Reply 13, no reset
- [ ] **5-2 every ~60s** while still parked / session open
- [ ] 5-3 after ~15 minutes stopped
- [ ] 6-2 continues; status has `ST_DRIVER` when logged in
- [ ] URC log clearly reduced

## Main files

- [`app_nasa.c`](app_nasa.c) — 5-2 / Park / Work
- [`app_gps.c`](app_gps.c) / [`app_gps.h`](app_gps.h)
- [`app_cmd.c`](app_cmd.c) / [`app_cfg.c`](app_cfg.c) / [`drv_en25qh64a.c`](drv_en25qh64a.c)
- [`sc_application.c`](sc_application.c) / [`app_config.h`](app_config.h)

## Out of scope

- Backup of message 9
- EN25 hardware fix
- Changing protocol fields of messages 5/6
