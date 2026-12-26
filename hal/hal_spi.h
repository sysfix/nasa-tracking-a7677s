/**
 * @file    hal_spi.h
 * @brief   HAL - SPI Bus Abstraction (used for Flash EN25QH64A / W25Q64)
 *
 * drv_en25qh64a.c calls only HAL_SPI_*. Implementation: port/<chip>/port_periph.c
 * using sAPI_SpiWriteBytesEx / sAPI_SpiReadBytesEx.
 */
#ifndef HAL_SPI_H
#define HAL_SPI_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Handle representing one SPI bus/device */
typedef struct {
    int index;      /**< SPI index (1 = SSP0 on A7677S MANS) */
    int _reserved;  /**< Padding / future expansion */
} HalSpiDev_t;

/**
 * @brief  Initialize the SPI bus and configure speed, mode.
 * @param  dev       [out] SPI handle filled after a successful init.
 * @param  spiIndex  SPI bus index (1 on A7677S MANS).
 * @return 0 on success, -1 on failure.
 */
int HAL_SPI_Init(HalSpiDev_t *dev, int spiIndex);

/**
 * @brief  Write data (do not read a response).
 * @param  dev   SPI handle.
 * @param  data  Data buffer to write.
 * @param  len   Number of bytes to write.
 * @return 0 on success.
 */
int HAL_SPI_Write(HalSpiDev_t *dev, const uint8_t *data, uint32_t len);

/**
 * @brief  Write a command then read the response (full-duplex in the NOR Flash style).
 * @param  dev     SPI handle.
 * @param  cmd     Command buffer (tx).
 * @param  cmdLen  Command length (bytes).
 * @param  rxBuf   Buffer receiving returned data.
 * @param  rxLen   Number of bytes to read.
 * @return 0 on success.
 */
int HAL_SPI_Read(HalSpiDev_t *dev,
                 const uint8_t *cmd, uint32_t cmdLen,
                 uint8_t *rxBuf, uint32_t rxLen);

/**
 * @brief  Set the CS level on custom SPI (for the NPN C1815 logic-inverter circuit).
 * @param  dev    SPI handle.
 * @param  level  0 = deassert, 1 = assert.
 */
int HAL_SPI_CustomCsSetLevel(HalSpiDev_t *dev, int level);

#ifdef __cplusplus
}
#endif

#endif /* HAL_SPI_H */
