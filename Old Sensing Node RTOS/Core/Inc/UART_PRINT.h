#ifndef UART_PRINT_H
#define UART_PRINT_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>

// Tell the compiler that huart2 exists somewhere else (in main.c)
extern UART_HandleTypeDef huart2;

#define HUART 		huart2	// Define your pin
#define MAX_MES_LEN	(120)

#define uart_printf(fmt, ...)                          \
do {                                                   \
    char _out[MAX_MES_LEN];                                   \
    int _n = snprintf(_out, sizeof(_out), fmt, ##__VA_ARGS__); \
    if (_n > 0) {                                     \
        HAL_UART_Transmit(&HUART,                     \
                           (uint8_t*)_out,            \
                           (uint16_t)_n,               \
                           HAL_MAX_DELAY);             \
    }                                                  \
} while (0)

#endif /* UART_PRINT_H */
