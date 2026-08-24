/**
  ******************************************************************************
  * @file           : UART_RX.h
  * @brief          : Used for receivning int commands.
  * @authors		: Yousef Khaled
  ******************************************************************************
*/
#ifndef UART_RX_H
#define UART_RX_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>

// Tell the compiler that huartx exists somewhere else (in main.c)
extern UART_HandleTypeDef huart2;

#define RXUART 		huart2		// Define your pin
#define UART_HEADER 0xAA


uint8_t UART_Get_Received_Int(int8_t *value);

uint8_t UART_Get_Received_Float(float *value);




#endif /* UART_RX_H */
