/**
 * @file    hal_fs.h
 * @brief   HAL - File System Abstraction
 *
 * app_cfg.c and app_backup.c call only HAL_FS_*. The implementation uses
 * sAPI_fopen / sAPI_fread / sAPI_fwrite / sAPI_fclose / sAPI_fseek
 * from the SIMCom OpenSDK. When porting to a chip with FATFS or SPIFFS,
 * only the functions in port/<chip>/port_fs_fota.c need to be rewritten.
 */
#ifndef HAL_FS_H
#define HAL_FS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** File handle (opaque, maps to SIMCom SC_F_OBJ*) */
typedef void *HalFile_t;

/** Return value when opening a file fails */
#define HAL_FS_INVALID_HANDLE  ((HalFile_t)0)

/* Seek constants -- same as POSIX */
#define HAL_FS_SEEK_SET  0  /**< From start of file */
#define HAL_FS_SEEK_CUR  1  /**< From current position */
#define HAL_FS_SEEK_END  2  /**< From end of file */

/**
 * @brief  Open a file.
 * @param  path  Path (e.g. "C:/rv26.cfg" on SIMCom FS).
 * @param  mode  "r", "w", "rb", "wb", "r+b" ...
 * @return Valid handle, or HAL_FS_INVALID_HANDLE on failure.
 */
HalFile_t HAL_FS_Open(const char *path, const char *mode);

/**
 * @brief  Close a file.
 * @return 0 on success.
 */
int HAL_FS_Close(HalFile_t f);

/**
 * @brief  Read data from a file.
 * @param  buf   Receive buffer.
 * @param  size  Number of bytes to read.
 * @return Actual bytes read, or -1 on error.
 */
int HAL_FS_Read(HalFile_t f, void *buf, uint32_t size);

/**
 * @brief  Write data to a file.
 * @param  buf   Write buffer.
 * @param  size  Number of bytes to write.
 * @return Actual bytes written, or -1 on error.
 */
int HAL_FS_Write(HalFile_t f, const void *buf, uint32_t size);

/**
 * @brief  Move the read/write pointer in a file.
 * @param  offset  Offset (bytes).
 * @param  whence  HAL_FS_SEEK_SET / SEEK_CUR / SEEK_END.
 * @return New position from start of file, or -1 on error.
 */
int HAL_FS_Seek(HalFile_t f, int32_t offset, int whence);

/**
 * @brief  Get file size (bytes).
 * @return Size, or -1 on error.
 */
int HAL_FS_Size(HalFile_t f);

/**
 * @brief  Delete a file.
 * @return 0 on success.
 */
int HAL_FS_Delete(const char *path);

#ifdef __cplusplus
}
#endif

#endif /* HAL_FS_H */
