#ifndef FORCE_SENSOR_APP_H
#define FORCE_SENSOR_APP_H
#include "main.h"
void ForceSensor_Init(SPI_HandleTypeDef *spi, UART_HandleTypeDef *uart);
void ForceSensor_Process(void);
#endif
