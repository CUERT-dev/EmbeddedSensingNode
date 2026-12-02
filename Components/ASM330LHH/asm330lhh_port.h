/**
 * @file asm330lhh_port.h
 * @brief STM32 HAL SPI platform layer for the ST ASM330LHH driver.
 *
 * The official asm330lhh_reg.c/.h files remain unchanged.
 */

#ifndef ASM330LHH_PORT_H
#define ASM330LHH_PORT_H

#include "main.h"              /* CubeMX-generated header; includes the STM32 HAL */
#include "asm330lhh_reg.h"

#ifdef __cplusplus
extern "C" {
#endif

/* SPI transaction timeout in milliseconds. Override before including this
 * header if your application needs a different value. */
#ifndef ASM330LHH_SPI_TIMEOUT_MS
#define ASM330LHH_SPI_TIMEOUT_MS 100U
#endif

typedef struct
{
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef      *cs_port;
    uint16_t           cs_pin;
} asm330lhh_port_t;

/**
 * @brief Configure the ST driver context to use this SPI port.
 *
 * The CS GPIO must already be configured as an output and should be set HIGH
 * before calling this function.
 *
 * @param ctx      ST driver context to initialize.
 * @param port     Storage for the platform handle (must remain alive).
 * @param hspi     Initialized STM32 HAL SPI handle.
 * @param cs_port  GPIO port containing the sensor CS pin.
 * @param cs_pin   Sensor CS pin.
 * @return HAL_OK on success, HAL_ERROR for invalid arguments.
 */
HAL_StatusTypeDef ASM330LHH_Port_Init(stmdev_ctx_t *ctx,
                                      asm330lhh_port_t *port,
                                      SPI_HandleTypeDef *hspi,
                                      GPIO_TypeDef *cs_port,
                                      uint16_t cs_pin);

/* These callbacks are assigned to ctx->read_reg and ctx->write_reg. */
int32_t ASM330LHH_Port_Read(void *handle,
                            uint8_t reg,
                            uint8_t *data,
                            uint16_t len);

int32_t ASM330LHH_Port_Write(void *handle,
                             uint8_t reg,
                             const uint8_t *data,
                             uint16_t len);

void ASM330LHH_Port_Delay(uint32_t millisec);

#ifdef __cplusplus
}
#endif

#endif /* ASM330LHH_PORT_H */
