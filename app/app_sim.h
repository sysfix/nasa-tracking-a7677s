#ifndef APP_SIM_H
#define APP_SIM_H

/**
 * Track SIM removal / insertion when the module does not report a URC (hot swap not
 * enabled or the board does not wire SIM_DET): poll SIM status periodically.
 *
 * - SIM lost: notify NASA, then after a while toggle radio off / on (CFUN 0/1)
 *   periodically so the module re-reads the SIM slot, because a SIM inserted after
 *   boot is not detected automatically.
 * - SIM present again or SIM changed (different ICCID): reconfigure SMS and ask NASA
 *   to log in again with the new ICCID.
 *
 * Call SIM_Poll() frequently (about every 1 second) from the SMS task; the function
 * rate-limits itself and may block for a few seconds while toggling the radio.
 */
void SIM_Poll(void);

/** @return 1 if the SIM is ready, 0 if not / unknown */
int SIM_IsReady(void);

#endif /* APP_SIM_H */
