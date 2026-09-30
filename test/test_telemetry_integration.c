#include "unity.h"
#include "telemetry_stm32.h"
#include "telemetry_esp32.h"
#include "mqtt_publish.h"
#include "uart_relay.h"
#include "bmi160.h"
#include <string.h>

void Mock_BMI160_SetChipId(uint8_t chip_id);
void Mock_BMI160_SetBusStatus(bool bus_ok);

static I2C_HandleTypeDef mock_i2c;
static UART_HandleTypeDef mock_uart2;



/**
 * @brief UT-008 (Part 1): Integration test for Farah's Telemetry_ReadStm32.
 * Verifies that sensor reading, GPS parsing, and filtering pack into a complete TelemetryPacket.
 */
void test_Integration_STM32_ReadsSensorsAndPacksTelemetryPacket(void) {
    TelemetryPacket packet = {0};

    HAL_StatusTypeDef status = Telemetry_ReadStm32(&mock_i2c, &packet);

    TEST_ASSERT_EQUAL_INT(HAL_OK, status);
    TEST_ASSERT_TRUE_MESSAGE(packet.has_fix, "TelemetryPacket should indicate valid GPS fix");
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.05f, packet.accel_x);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.98f, packet.accel_z);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 30.01f, packet.latitude);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 31.20f, packet.longitude);
}

/**
 * @brief UT-008 (Part 2): Integration test for Ali's Telemetry_RelayEsp32.
 * Simulates receiving a packet over UART and immediately relaying it via MQTT publish.
 */
void test_Integration_ESP32_RelaysPacketFromUARTToMQTT(void) {
    TelemetryPacket sample_packet = {
        .accel_x = 0.5f, .accel_y = -0.5f, .accel_z = 0.98f,
        .gyro_x = 1.0f,  .gyro_y = 2.0f,   .gyro_z = 3.0f,
        .latitude = 30.02f, .longitude = 31.21f,
        .has_fix = true, .timestamp_ms = 9999
    };

    /* STM32 transmits packet onto the UART link */
    HAL_StatusTypeDef tx_status = UART_SendTelemetryPacket(&mock_uart2, &sample_packet);
    TEST_ASSERT_EQUAL_INT(HAL_OK, tx_status);

    /* ESP32 executes relay loop */
    esp_err_t relay_status = Telemetry_RelayEsp32();
    TEST_ASSERT_EQUAL_INT(ESP_OK, relay_status);

    /* Verify MQTT received exactly what was sent */
    const char *payload = Mock_MQTT_GetLastPublishedJson();
    TEST_ASSERT_NOT_NULL(payload);
    TEST_ASSERT_NOT_NULL(strstr(payload, "\"timestamp\":9999"));
}

/**
 * @brief Test ESP32 relay behavior when no new UART data has arrived (idle loop).
 * Must return ESP_OK and not attempt MQTT publish.
 */
void test_Integration_ESP32_IdleLoop_ReturnsOkWithoutPublish(void) {
    Mock_UART_Reset();
    Mock_MQTT_Reset();

    esp_err_t status = Telemetry_RelayEsp32();

    TEST_ASSERT_EQUAL_INT(ESP_OK, status);
    TEST_ASSERT_EQUAL_STRING("", Mock_MQTT_GetLastPublishedJson());
}
