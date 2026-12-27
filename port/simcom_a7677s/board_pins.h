/**
 * @file    board_pins.h
 * @brief   Hardware pins / channels of the RV26 board on the SIMCom A7677S module
 *
 * Every module-dependent GPIO pad number and SPI / I2C / ADC channel lives here, so
 * app/app_config.h does not contain module pin numbers. Each port (port/<chip>/) provides
 * its own board_pins.h with the same macro names. Values are wrapped in #ifndef so
 * they can still be overridden with -D at build time.
 */
#ifndef BOARD_PINS_H
#define BOARD_PINS_H

/*
 * RV26 board GPIO on A7677S — pads from A7670C_MANS_LANS_GPIO.h (same
 * ASR1606 family). SC_MODULE_GPIO_00 exists only when FEATURE_SIMCOM_NORI; use a fixed
 * pad number. Change when the PCB schematic differs.
 *
 * Per schematic_TRACKING (KiCad, 15/06/2026):
 *  - LED_GPS  pin4  (GPIO_00, pad 80) / LED_MEM pin5 (GPIO_01, pad 32) / LED_NET pin7 (GPIO_03, pad 74)
 *  - ACC      pin52 (GPIO_09, pad 28): Q5 C1815 inverter, 10K pull-up to 1V8 -> low = ACC on
 *  - GPIO_OUT pin48 (GPIO_08, pad 77): Q4 C1815 open-collector to J2 pin 4 (high = closed)
 *  - GSENSOR_INT pin36 (GPIO_14, pad 12) = LIS3DSH INT1
 * Flash CS is pin12 (pad 17) — must not be shared with LED/DOUT.
 */
#ifndef GPIO_LED_NET
#define GPIO_LED_NET 74 /* SC_MODULE_GPIO_03 / pin7 (LED_NET) */
#endif
#ifndef GPIO_LED_PWR
#define GPIO_LED_PWR 32 /* SC_MODULE_GPIO_01 / pin5 (LED_MEM) */
#endif
#ifndef GPIO_LED_GNSS
#define GPIO_LED_GNSS 80 /* SC_MODULE_GPIO_00 / pin4 (LED_GPS) */
#endif
#ifndef GPIO_DOUT
#define GPIO_DOUT 77 /* SC_MODULE_GPIO_08 / pin48 (GPIO_OUT) */
#endif
#ifndef GPIO_ACC_IN
#define GPIO_ACC_IN 28 /* SC_MODULE_GPIO_09 / pin52 (ACC) */
#endif

/*
 * External SPI flash EN25QH64A on A7677S MANS (SC_SPI_1606_PIN):
 *  - SPI channel 0 = SSP0 data (confirmed on the board: JEDEC ID EF 40 17): pin11 CLK (pad16), pin13 MOSI (pad19), pin14 MISO (pad18)
 *  - Flash CS#: pin12 (pad 17, GPIO_35/SSP0_CS), driven by the driver via GPIO.
 *    Chip-select level FLASH_SPI_CS_ACTIVE_LEVEL is tried first; EN25_Init still tries
 *    the opposite level for diagnosis (old board: pin19 through NPN C1815 logic invert, level 1)
 */
#ifndef FLASH_SPI_INDEX
#define FLASH_SPI_INDEX 0
#endif
#ifndef FLASH_SPI_CS_PIN
#define FLASH_SPI_CS_PIN 17 /* SC_MODULE_GPIO_35 / pin12 */
#endif
#ifndef FLASH_SPI_CS_ACTIVE_LEVEL
#define FLASH_SPI_CS_ACTIVE_LEVEL 0 /* CS# wired directly (active low) */
#endif

/* LIS3DSH INT1: GSENSOR_INT pin36 (pad 12). Set -1 if the board does not wire INT1 */
#ifndef LIS3DSH_INT1_PIN
#define LIS3DSH_INT1_PIN 12 /* SC_MODULE_GPIO_14 / pin36 */
#endif

#if (GPIO_LED_PWR == FLASH_SPI_CS_PIN) || (GPIO_LED_NET == FLASH_SPI_CS_PIN) || \
    (GPIO_LED_GNSS == FLASH_SPI_CS_PIN) || (GPIO_DOUT == FLASH_SPI_CS_PIN) || \
    (GPIO_ACC_IN == FLASH_SPI_CS_PIN) || (LIS3DSH_INT1_PIN == FLASH_SPI_CS_PIN)
#error "FLASH_SPI_CS_PIN conflicts with GPIO LED/DOUT/ACC/INT1 — Flash CS must be a dedicated pin"
#endif
#if (LIS3DSH_INT1_PIN >= 0) && ((GPIO_LED_PWR == LIS3DSH_INT1_PIN) || (GPIO_LED_NET == LIS3DSH_INT1_PIN) || \
    (GPIO_LED_GNSS == LIS3DSH_INT1_PIN) || (GPIO_DOUT == LIS3DSH_INT1_PIN) || (GPIO_ACC_IN == LIS3DSH_INT1_PIN))
#error "LIS3DSH_INT1_PIN conflicts with GPIO LED/DOUT/ACC"
#endif

/* Supply voltage measurement: ADC_VIN connected to ADC2 (ADC1 floating). sAPI_ReadAdc: 1 = ADC1, 2 = ADC2 */
#ifndef VOLT_ADC_CHANNEL
#define VOLT_ADC_CHANNEL 2
#endif

/* LIS3DSH: channel 0 = CI2C (pin37 SDA / pin38 SCL on the A767x family) — confirmed on the board */
#ifndef LIS3DSH_I2C_CHANNEL
#define LIS3DSH_I2C_CHANNEL 0
#endif

#endif /* BOARD_PINS_H */
