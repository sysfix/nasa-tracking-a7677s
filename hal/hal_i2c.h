/**
 * @file    hal_i2c.h
 * @brief   HAL - I2C Bus Abstraction (used for the LIS3DSH accelerometer)
 *
 * drv_lis3dsh.c calls only HAL_I2C_*. Implementation: port/<chip>/port_periph.c
 * using sAPI_I2CConfigInit / sAPI_I2CRead / sAPI_I2CWrite.
 */
#ifndef HAL_I2C_H
#define HAL_I2C_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  Initialize an I2C channel (master).
 * @param  channel  Module I2C channel (0 = CI2C pin37/38 on the A767x family).
 * @param  fast     1 = 400 kHz, 0 = 100 kHz.
 * @return 0 on success, -1 on failure.
 */
int HAL_I2C_Init(int channel, int fast);

/**
 * @brief  Sequential read from an 8-bit register (write address, repeated start, read).
 * @param  channel  I2C channel.
 * @param  addr7    7-bit slave address (e.g. 0x1D).
 * @param  reg      Register address.
 * @param  buf      Receive buffer.
 * @param  len      Number of bytes to read.
 * @return 0 on success, -1 on bus error / NACK.
 */
int HAL_I2C_ReadReg(int channel, uint8_t addr7, uint8_t reg, uint8_t *buf, uint16_t len);

/**
 * @brief  Sequential write to an 8-bit register.
 * @return 0 on success, -1 on bus error / NACK.
 */
int HAL_I2C_WriteReg(int channel, uint8_t addr7, uint8_t reg, const uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* HAL_I2C_H */
