#ifndef TELEMETRY_ESP32_H
#define TELEMETRY_ESP32_H

#include "mock_esp.h"
#include "telemetry.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Relays TelemetryPacket received from STM32 over UART to HiveMQ broker over WiFi.
 * Calls Boda's UART_ReceiveTelemetryPacket, then Ahmed's MQTT_PublishTelemetry.
 * @return ESP_OK if no packet to send or published successfully, ESP_FAIL on publish failure.
 */
esp_err_t Telemetry_RelayEsp32(void);

#ifdef __cplusplus
}
#endif

#endif /* TELEMETRY_ESP32_H */
