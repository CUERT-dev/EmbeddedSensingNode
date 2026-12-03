#ifndef GNSS1A1_CONF_H
#define GNSS1A1_CONF_H

#include "stm32g4xx_hal.h"
#include "stm32g4xx_nucleo_errno.h"

#define GNSS1A1_RST_PORT GPIOA
#define GNSS1A1_RST_PIN GPIO_PIN_8
#define GNSS1A1_WAKEUP_PORT GPIOA
#define GNSS1A1_WAKEUP_PIN GPIO_PIN_5
#define GNSS1A1_GNSS_RST GNSS1A1_GNSS_Rst

int32_t GNSS_Port_UART_Init(void);
int32_t GNSS_Port_UART_DeInit(void);
int32_t GNSS1A1_GNSS_UART_Transmit_IT(uint16_t DevAddr, uint8_t *pData, uint16_t Length);
int32_t GNSS1A1_GNSS_UART_Receive_IT(uint16_t DevAddr, uint8_t *pData, uint16_t Length);
void GNSS1A1_GNSS_UART_ClearOREF(void);
int32_t GNSS1A1_GNSS_GetTick(void);

#define USE_I2C 0U
#define USE_GNSS1A1_GNSS_TESEO_LIV3F 1U

#define GNSS1A1_GNSS_UART_INIT GNSS_Port_UART_Init

#define GNSS1A1_GNSS_UART_DEINIT GNSS_Port_UART_DeInit

#define GNSS1A1_GNSS_UART_TRANSMIT_IT GNSS1A1_GNSS_UART_Transmit_IT

#define GNSS1A1_GNSS_UART_RECEIVE_IT GNSS1A1_GNSS_UART_Receive_IT

#define GNSS1A1_GNSS_UART_CLEAR_OREF GNSS1A1_GNSS_UART_ClearOREF

#define GNSS1A1_GNSS_GET_TICK GNSS1A1_GNSS_GetTick

#endif
