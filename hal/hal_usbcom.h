/**
 * @file    hal_usbcom.h
 * @brief   HAL - USB virtual COM port (module USB AT port)
 *
 * After HAL_USBCOM_Open(), data the PC sends to the USB AT port is forwarded to the app
 * (no longer going into the module AT command processor). Received data is copied into
 * a ring buffer in the SDK callback; the app task reads it with HAL_USBCOM_Read().
 */
#ifndef HAL_USBCOM_H
#define HAL_USBCOM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Register to receive data from the USB COM port. @return 0 = OK, -1 = error */
int HAL_USBCOM_Open(void);

/**
 * Read up to len bytes. Wait up to timeoutTicks if no data is available
 * (HAL_OS_WAIT_FOREVER = wait forever).
 * @return bytes read (0 = wait timed out)
 */
int HAL_USBCOM_Read(uint8_t *buf, uint32_t len, uint32_t timeoutTicks);

/**
 * Forward one AT command line (without CR LF) to the module AT processor;
 * the AT result is returned to the USB AT port. @return 0 = OK, -1 = error
 */
int HAL_USBCOM_AtSend(const char *line);

/** Receive-callback count, last length reported by the SDK, and last bytes read (diagnostics) */
void HAL_USBCOM_GetStats(uint32_t *cbCount, int *lastLen, int *lastRead);

/** Send data out the USB COM port. @return 0 = OK, -1 = error */
int HAL_USBCOM_Write(const uint8_t *data, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* HAL_USBCOM_H */
