#include "gnss1a1_gnss.h"
#include "main.h"

/* USART1 handle defined in main.c */
extern UART_HandleTypeDef huart1;

/* Initialize GNSS UART */
int32_t GNSS_Port_UART_Init(void)
{
    /* USART1 is already initialized in main.c */
    return 0;
}

/* Deinitialize GNSS UART */
int32_t GNSS_Port_UART_DeInit(void)
{
    return (HAL_UART_DeInit(&huart1) == HAL_OK) ? 0 : -1;
}

/* Transmit data to GNSS module */
int32_t GNSS1A1_GNSS_UART_Transmit_IT(uint16_t DevAddr, uint8_t *pData, uint16_t Length)
{
    (void)DevAddr;

    return (HAL_UART_Transmit_IT(&huart1, pData, Length) == HAL_OK) ? 0 : -1;
}

/* Receive data from GNSS module */
int32_t GNSS1A1_GNSS_UART_Receive_IT(uint16_t DevAddr, uint8_t *pData, uint16_t Length)
{
    (void)DevAddr;

    return (HAL_UART_Receive_IT(&huart1, pData, Length) == HAL_OK) ? 0 : -1;
}

/* Clear UART overrun error */
void GNSS1A1_GNSS_UART_ClearOREF(void)
{
    __HAL_UART_CLEAR_OREFLAG(&huart1);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        TESEO_LIV3F_UART_RxCb();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        HAL_UART_AbortReceive(huart);
        TESEO_LIV3F_UART_ErrorCb();
    }
}

/* System tick */
int32_t GNSS1A1_GNSS_GetTick(void)
{
    return (int32_t)HAL_GetTick();
}
