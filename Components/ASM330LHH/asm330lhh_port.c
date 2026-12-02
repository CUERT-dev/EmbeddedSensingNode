/**
 * @file asm330lhh_port.c
 * @brief STM32 HAL SPI platform layer for the ST ASM330LHH driver.
 */

#include "asm330lhh_port.h"

static void ASM330LHH_CS_Low(const asm330lhh_port_t *port)
{
    HAL_GPIO_WritePin(port->cs_port, port->cs_pin, GPIO_PIN_RESET);
}

static void ASM330LHH_CS_High(const asm330lhh_port_t *port)
{
    HAL_GPIO_WritePin(port->cs_port, port->cs_pin, GPIO_PIN_SET);
}

HAL_StatusTypeDef ASM330LHH_Port_Init(stmdev_ctx_t *ctx,
                                      asm330lhh_port_t *port,
                                      SPI_HandleTypeDef *hspi,
                                      GPIO_TypeDef *cs_port,
                                      uint16_t cs_pin)
{
    if ((ctx == NULL) || (port == NULL) || (hspi == NULL) ||
        (cs_port == NULL) || (cs_pin == 0U))
    {
        return HAL_ERROR;
    }

    port->hspi = hspi;
    port->cs_port = cs_port;
    port->cs_pin = cs_pin;

    /* Keep the sensor deselected while idle. */
    ASM330LHH_CS_High(port);

    ctx->write_reg = ASM330LHH_Port_Write;
    ctx->read_reg  = ASM330LHH_Port_Read;
    ctx->mdelay    = ASM330LHH_Port_Delay;
    ctx->handle    = port;

    return HAL_OK;
}

int32_t ASM330LHH_Port_Read(void *handle,
                            uint8_t reg,
                            uint8_t *data,
                            uint16_t len)
{
    asm330lhh_port_t *port = (asm330lhh_port_t *)handle;
    uint8_t address;
    HAL_StatusTypeDef status;

    if ((port == NULL) || (port->hspi == NULL) ||
        (port->cs_port == NULL) || (data == NULL) || (len == 0U))
    {
        return -1;
    }

    /* ASM330LHH SPI protocol: bit 7 = read. For burst reads, the sensor's
     * register auto-increment (IF_INC) must be enabled in CTRL3_C. */
    address = (uint8_t)(reg | 0x80U);

    ASM330LHH_CS_Low(port);

    status = HAL_SPI_Transmit(port->hspi,
                              &address,
                              1U,
                              ASM330LHH_SPI_TIMEOUT_MS);

    if (status == HAL_OK)
    {
        /* HAL_SPI_Receive clocks out dummy bytes while receiving data. */
        status = HAL_SPI_Receive(port->hspi,
                                 data,
                                 len,
                                 ASM330LHH_SPI_TIMEOUT_MS);
    }

    ASM330LHH_CS_High(port);

    return (status == HAL_OK) ? 0 : -1;
}

int32_t ASM330LHH_Port_Write(void *handle,
                             uint8_t reg,
                             const uint8_t *data,
                             uint16_t len)
{
    asm330lhh_port_t *port = (asm330lhh_port_t *)handle;
    uint8_t address;
    HAL_StatusTypeDef status;

    if ((port == NULL) || (port->hspi == NULL) ||
        (port->cs_port == NULL) || (data == NULL) || (len == 0U))
    {
        return -1;
    }

    /* Bit 7 = 0 for a write transaction. */
    address = (uint8_t)(reg & 0x7FU);

    ASM330LHH_CS_Low(port);

    status = HAL_SPI_Transmit(port->hspi,
                              &address,
                              1U,
                              ASM330LHH_SPI_TIMEOUT_MS);

    if (status == HAL_OK)
    {
        status = HAL_SPI_Transmit(port->hspi,
                                  (uint8_t *)data,
                                  len,
                                  ASM330LHH_SPI_TIMEOUT_MS);
    }

    ASM330LHH_CS_High(port);

    return (status == HAL_OK) ? 0 : -1;
}

void ASM330LHH_Port_Delay(uint32_t millisec)
{
    HAL_Delay(millisec);
}
