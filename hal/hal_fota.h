/**
 * @file    hal_fota.h
 * @brief   HAL - FOTA Abstraction (remote update of customer_app.bin / system firmware)
 */
#ifndef HAL_FOTA_H
#define HAL_FOTA_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  Download the application package (customer_app.bin) to the update partition. The function blocks
 *         until the download finishes or fails.
 * @param  url Full URL: http:// | https:// | ftp:// | ftps://
 * @param  recvTimeoutMs Timeout waiting for server data (ms)
 * @return 0 on success, -1 if parameters are invalid, >0 is an SDK error code
 *         (SCAppDwonLoadReturnCode)
 */
int HAL_FOTA_AppDownload(const char *url, uint32_t recvTimeoutMs);

/**
 * @brief  Verify CRC of the just-downloaded application package. Only when this returns 0 will the
 *         bootloader load the new package on the next reset.
 * @param  outSize Package size (bytes), may be NULL
 * @return 0 if the package is valid, nonzero on error
 */
int HAL_FOTA_AppPackageVerify(uint32_t *outSize);

/**
 * System FOTA progress callback, invoked by the SDK from its task (do not block
 * in the callback): 0..99 = percent downloaded, 100 = download + verify complete (needs
 * reset to apply), any other value = error.
 */
typedef int (*HalFotaSysCb_t)(int status);

/**
 * @brief  Start system FOTA (system_patch.bin delta package created with adiff).
 *         Returns immediately; result is reported via the callback.
 * @param  url http:// | https:// | ftp://[user:pass@]host[:port]/path
 * @param  cb  Progress callback
 * @return 0 if the FOTA service started, <0 on error (-1 invalid parameters, other
 *         negative codes are from sAPI_FotaServiceBegin)
 */
int HAL_FOTA_SysStart(const char *url, HalFotaSysCb_t cb);

#ifdef __cplusplus
}
#endif

#endif /* HAL_FOTA_H */
