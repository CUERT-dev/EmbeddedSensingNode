#ifndef MAGNETOMETER_MONITOR_H
#define MAGNETOMETER_MONITOR_H

#include "stm32g4xx_hal.h"

void MagnetometerMonitor_Init(I2C_HandleTypeDef *i2c, UART_HandleTypeDef *uart);
void MagnetometerMonitor_Process(void);

#endif
