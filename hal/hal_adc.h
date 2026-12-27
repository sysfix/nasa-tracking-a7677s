/**
 * @file    hal_adc.h
 * @brief   HAL - ADC Abstraction
 */
#ifndef HAL_ADC_H
#define HAL_ADC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  Read the actual voltage at the ADC pin (unit: mV)
 * @param  channel ADC channel to read (1 = ADC1, 2 = ADC2; supply voltage is on ADC2)
 * @return Voltage read at the ADC pin in millivolts (mV)
 */
uint32_t HAL_ADC_ReadMv(int channel);

#ifdef __cplusplus
}
#endif

#endif /* HAL_ADC_H */
