#include "sensor_dma.h"
#include "main.h"
#include "spi.h"
#include "usart.h"
extern DMA_HandleTypeDef hdma_spi1_rx, hdma_spi1_tx, hdma_usart1_rx;
static void init(DMA_HandleTypeDef *h, DMA_Channel_TypeDef *channel,
                 uint32_t request, uint32_t direction, uint32_t mode)
{
    h->Instance = channel;
    h->Init.Request = request;
    h->Init.Direction = direction;
    h->Init.PeriphInc = DMA_PINC_DISABLE;
    h->Init.MemInc = DMA_MINC_ENABLE;
    h->Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    h->Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    h->Init.Mode = mode;
    h->Init.Priority = DMA_PRIORITY_HIGH;
    if (HAL_DMA_Init(h) != HAL_OK) Error_Handler();
}
void SensorDMA_Init(void)
{
    if (hspi1.hdmarx && hspi1.hdmatx && huart1.hdmarx) return;
    __HAL_RCC_DMAMUX1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    init(&hdma_spi1_rx, DMA1_Channel1, DMA_REQUEST_SPI1_RX, DMA_PERIPH_TO_MEMORY, DMA_NORMAL);
    init(&hdma_spi1_tx, DMA1_Channel2, DMA_REQUEST_SPI1_TX, DMA_MEMORY_TO_PERIPH, DMA_NORMAL);
    init(&hdma_usart1_rx, DMA1_Channel3, DMA_REQUEST_USART1_RX, DMA_PERIPH_TO_MEMORY, DMA_CIRCULAR);
    __HAL_LINKDMA(&hspi1, hdmarx, hdma_spi1_rx);
    __HAL_LINKDMA(&hspi1, hdmatx, hdma_spi1_tx);
    __HAL_LINKDMA(&huart1, hdmarx, hdma_usart1_rx);
    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 5, 0);
    HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 5, 0);
    HAL_NVIC_SetPriority(DMA1_Channel3_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);
    HAL_NVIC_EnableIRQ(DMA1_Channel3_IRQn);
    HAL_NVIC_SetPriority(SPI1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(SPI1_IRQn);
}

