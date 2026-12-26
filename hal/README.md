# HAL (Hardware Abstraction Layer) Architecture & Portability Guide

The **HAL Abstraction Layer** lets the **NASA Tracking** application keep 100% of application source (directory `app/`: `app_main.c`, `app_*.c`, `drv_*.c`) separate from the hardware vendor SDK (SIMCom OpenSDK).

---

## System architecture

```
+-------------------------------------------------------------------+
|                     APPLICATION LAYER (Logic)                     |
|                                                                   |
|   app_main.c | app_nasa.c | app_gps.c | app_cfg.c | ...            |
|   drv_en25qh64a.c  | app_network.c | app_sms.c | app_backup.c     |
+-------------------------------------------------------------------+
                                  |
                                  | #include "hal/hal_*.h"
                                  v
+-------------------------------------------------------------------+
|                        HAL CONTRACT LAYER                         |
|                                                                   |
|  hal_log.h | hal_os.h  | hal_gpio.h | hal_net.h                   |
|  hal_gnss.h| hal_spi.h | hal_fs.h   | hal_sms.h                   |
|  hal_adc.h                                                        |
+-------------------------------------------------------------------+
                                  |
               +------------------+------------------+
               | (standard interface / Non-SDK)      |
               v                                     v
+-----------------------------+     +-------------------------------+
| port/simcom_a7677s/         |     | port/quectel_xxx/             |
|   port_*.c, board_pins.h    |     |   port_*.c, board_pins.h      |
|  (SIMCom A7677S SDK Calls)  |     |  (Quectel OpenCPU Calls)      |
+-----------------------------+     +-------------------------------+
```

---

## HAL API modules

| Interface Header | Wrapped function | Responsibility |
|---|---|---|
| `hal/hal_log.h` | Debug log | Wrap log printing over the debug UART (`HAL_LOG`) |
| `hal/hal_os.h` | RTOS Core | Create Task, Delay, Mutex, system Reset, Ticks |
| `hal/hal_gpio.h` | Digital I/O | Configure Input/Output, Read/Write pin state, Pull-up/down |
| `hal/hal_net.h` | TCP & Cell Network | PDP Activation, TCP Connect/Send/Recv non-blocking, CSQ, IMEI/ICCID |
| `hal/hal_gnss.h` | GNSS/GPS | Read RTC, Enable/Disable GNSS, Listen for positioning URCs via Callback |
| `hal/hal_spi.h` | SPI Bus | Configure SPI, Transmit/Receive buffers for NOR Flash |
| `hal/hal_i2c.h` | I2C Bus | Configure I2C channel, Read/Write 8-bit registers (LIS3DSH accelerometer) |
| `hal/hal_fs.h` | File System | Read/Write/Delete files on internal Flash (EFS) |
| `hal/hal_sms.h` | Short Message | Configure CNMI, Read/Delete/Send SMS, Receive SMS URCs |
| `hal/hal_adc.h` | ADC | Read actual voltage at an ADC pin (mV), for example ADC1/ADC.PWR |
| `hal/hal_usbcom.h` | USB virtual COM | Receive / send data on the USB AT port (configured with `na` / `sa` commands) |

---

## Porting guide: moving to a new chip

When moving from **SIMCom A7677S** to any other chip / modem family (for example Quectel EC600S, Fibocom L610, ESP32, STM32 Cellular...):

### Golden rules
1. **Do not** edit any `hal/*.h` file (unless adding a new API for the whole project).
2. **Do not** edit any application file in `app/`.
3. Code in `port/` **does not** call functions or include headers from `app/` (the only exception: `port_entry.c` calls `APP_Main()`). Data goes up to the app through callbacks that the app registers, for example `HAL_GNSS_SetLineCallback()`.

### Step 1: Create implementation files for the new chip
Create a new port directory next to `port/simcom_a7677s/`, for example:
```bash
port/quectel_ec600s/port_entry.c, port_os.c, port_net.c, ... , board_pins.h
```

### Step 2: Implement the contract functions
The new port directory must also have an entry point in the new SDK’s style (see the sample `port/simcom_a7677s/port_entry.c`): after SDK init, call `APP_Main()` (declared in `app/app_main.h`).

In the new chip’s `port_*.c` files (grouped like `port/simcom_a7677s/`), `#include` the new chip headers (for example `ql_api_*.h`) and re-implement every function in the `hal/*.h` contract:

```c
#include "ql_api_osi.h"   /* Quectel SDK */
#include "ql_api_nw.h"
#include "hal_log.h"
#include "hal_os.h"
/* ... include the hal_*.h headers ... */

void HAL_LOG_Print(const char *fmt, ...) {
    /* Implement via va_list and QL_LOG */
}

int HAL_OS_TaskCreate(HalTaskRef_t *ref, void *stack, uint32_t stackSize,
                      int priority, const char *name,
                      void (*fn)(void *), void *arg) {
    /* Implement via ql_rtos_task_create */
}
```

### Step 3: Update the build system
The source list lives in `app/app_sources.cmake` (the SDK root CMakeLists.txt only `INCLUDE`s this file). Change the port directory there:

```cmake
# app/app_sources.cmake
SET(NASA_PORT_DIR ${NASA_ROOT_DIR}/port/quectel_ec600s)
...
    ${NASA_PORT_DIR}/port_entry.c
    ${NASA_PORT_DIR}/port_os.c
    ...
```

---

## Parallel teamwork workflow

- **Application developer:**
  - Cares only about business logic (`app_nasa.c`, `app_gps.c`...) and calling `HAL_*` functions.
  - Can write logic even before real hardware exists by stubbing/mocking the `HAL_*` functions.
- **Hardware / driver developer:**
  - Works only in `port/<chip>/`.
  - Configures GPIO pins, tunes SPI clock, optimizes PDP/Socket according to the chip vendor recommendations without affecting application source.
