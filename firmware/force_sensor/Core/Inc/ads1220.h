#ifndef ADS1220_H
#define ADS1220_H

#include "main.h"

#define ADS1220_GAIN 32U

HAL_StatusTypeDef ADS1220_Init(SPI_HandleTypeDef *spi);
HAL_StatusTypeDef ADS1220_Read(int32_t *raw, uint32_t *sample_ms, uint32_t timeout_ms);

#endif
