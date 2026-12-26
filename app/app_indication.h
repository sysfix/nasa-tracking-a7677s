/**
 * @file app_indication.h
 * @brief LED / ACC Status Indication Module -- NASA Tracking
 *
 * Manage status LEDs (GNSS, NET, PWR), read the ACC input with debounce,
 * synchronize the DOUT relay, and monitor Watchdog timeout.
 */
#ifndef APP_INDICATION_H
#define APP_INDICATION_H

/**
 * Start the background LED / ACC / Watchdog indication task.
 * @return 0 on success, -1 on failure.
 */
int INDICATION_TaskStart(void);

/** Wake gpio_status while it is waiting in deep sleep (called when leaving sleep) */
void INDICATION_Wake(void);

#endif /* APP_INDICATION_H */
