#ifndef MOCK_HAL_H
#define MOCK_HAL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    HAL_OK       = 0x00U,
    HAL_ERROR    = 0x01U,
    HAL_BUSY     = 0x02U,
    HAL_TIMEOUT  = 0x03U
} HAL_StatusTypeDef;

typedef struct {
    uint8_t Instance;
} I2C_HandleTypeDef;

typedef struct {
    uint8_t Instance;
} UART_HandleTypeDef;

#ifdef __cplusplus
}
#endif

#endif /* MOCK_HAL_H */
