/**
 * @file    hal_gpio.h
 * @brief   HAL - GPIO Abstraction: Config / Write / Read
 *
 * Pin numbers are integers (matching SDK pad values).
 * The app uses only HAL_GPIO_* functions and does not call sAPI_GpioConfig/SetValue/GetValue.
 */
#ifndef HAL_GPIO_H
#define HAL_GPIO_H

#ifdef __cplusplus
extern "C" {
#endif

/** GPIO pin direction */
typedef enum {
    HAL_GPIO_OUT = 0,   /**< Output */
    HAL_GPIO_IN  = 1    /**< Input  */
} HalGpioDir_t;

/** GPIO pin pull mode */
typedef enum {
    HAL_GPIO_PULL_NONE = 0, /**< No pull */
    HAL_GPIO_PULL_UP,       /**< Pull-up    */
    HAL_GPIO_PULL_DOWN      /**< Pull-down  */
} HalGpioPull_t;

/**
 * @brief  Configure a GPIO pin.
 * @param  pin   Pin number (SDK pad number).
 * @param  dir   HAL_GPIO_OUT or HAL_GPIO_IN.
 * @param  pull  Pull mode.
 */
void HAL_GPIO_Config(int pin, HalGpioDir_t dir, HalGpioPull_t pull);

/**
 * @brief  Write a logic level to a GPIO output pin.
 * @param  pin   Pin number.
 * @param  level 0 = LOW, 1 = HIGH.
 */
void HAL_GPIO_Write(int pin, int level);

/**
 * @brief  Read a logic level from a GPIO input pin.
 * @param  pin  Pin number.
 * @return 0 = LOW, 1 = HIGH, -1 = read error (pin not configured / invalid pad).
 */
int HAL_GPIO_Read(int pin);

/** Signal edge used for interrupt / wakeup */
typedef enum {
    HAL_GPIO_EDGE_RISE = 1,
    HAL_GPIO_EDGE_FALL = 2,
    HAL_GPIO_EDGE_BOTH = 3
} HalGpioEdge_t;

/** Callback invoked in interrupt context: may only set a flag, no logging / no waiting */
typedef void (*HalGpioWakeCb_t)(void);

/**
 * @brief  Configure an input pin (pull-up) with edge interrupt and allow waking
 *         the module while in sleep (sAPI_GpioWakeupEnable). The wakeup interrupt also
 *         disables system sleep (per SDK demo) so the task can handle it. At most 2 pins
 *         (ACC, accelerometer INT1), each with its own callback.
 * @return 0 = OK, -1 = SDK rejected (pin does not support wakeup) / no free slot
 */
int HAL_GPIO_WakeupEnable(int pin, HalGpioEdge_t edge, HalGpioWakeCb_t cb);

#ifdef __cplusplus
}
#endif

#endif /* HAL_GPIO_H */
