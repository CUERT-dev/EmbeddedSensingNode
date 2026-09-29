#ifndef TELEMETRY_STM32_H
#define TELEMETRY_STM32_H

#include "mock_hal.h"
#include "telemetry.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Combines Boody's IMU, Rodaina's GPS, and Rabe3's filter into a packed TelemetryPacket.
 * @param hi2c Pointer to I2C handle.
 * @param out_packet Pointer to TelemetryPacket filled by reference.
 * @return HAL_OK if all steps succeeded, HAL_ERROR if any failed.
 */
HAL_StatusTypeDef Telemetry_ReadStm32(I2C_HandleTypeDef *hi2c, TelemetryPacket *out_packet);

/**
 * @brief Sends packed TelemetryPacket over UART to ESP32: [0xAA] [Length] [Payload...] [Checksum].
 * @param huart2 Pointer to UART handle.
 * @param packet Pointer to const TelemetryPacket to transmit.
 * @return HAL_OK on successful transmission, HAL_ERROR otherwise.
 */
HAL_StatusTypeDef UART_SendTelemetryPacket(UART_HandleTypeDef *huart2, const TelemetryPacket *packet);

#ifdef __cplusplus
}
#endif

#endif /* TELEMETRY_STM32_H */
