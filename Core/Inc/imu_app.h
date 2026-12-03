#ifndef IMU_APP_H
#define IMU_APP_H

#include "stm32g4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

void IMU_App_Init(SPI_HandleTypeDef *spi, GPIO_TypeDef *cs_port, uint16_t cs_pin);
void IMU_App_Process(void);

#ifdef __cplusplus
}
#endif

#endif
