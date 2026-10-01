#define _DEFAULT_SOURCE
#define _GNU_SOURCE

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

#include "mock_hal.h"
#include "mock_esp.h"
#include "telemetry.h"
#include "bmi160.h"
#include "gps_neo6m.h"
#include "imu_filter.h"
#include "uart_relay.h"
#include "mqtt_publish.h"
#include "telemetry_stm32.h"
#include "telemetry_esp32.h"

/* =========================================================================
   1. BMI160 Mock & Implementation (Boody's contract)
   ========================================================================= */
static uint8_t s_mock_bmi160_chip_id = BMI160_CHIP_ID;
static bool s_mock_i2c_bus_ok = true;
static BMI160_Data s_mock_sensor_state = {
    .accel_x = 0.05f, .accel_y = -0.02f, .accel_z = 0.98f,
    .gyro_x = 1.2f,   .gyro_y = -0.5f,  .gyro_z = 0.1f
};

void Mock_BMI160_SetChipId(uint8_t chip_id) {
    s_mock_bmi160_chip_id = chip_id;
}

void Mock_BMI160_SetBusStatus(bool bus_ok) {
    s_mock_i2c_bus_ok = bus_ok;
}

void Mock_BMI160_SetSensorState(const BMI160_Data *data) {
    if (data) {
        s_mock_sensor_state = *data;
    }
}

void Mock_BMI160_Reset(void) {
    s_mock_bmi160_chip_id = BMI160_CHIP_ID;
    s_mock_i2c_bus_ok = true;
    s_mock_sensor_state.accel_x = 0.05f;
    s_mock_sensor_state.accel_y = -0.02f;
    s_mock_sensor_state.accel_z = 0.98f;
    s_mock_sensor_state.gyro_x  = 1.2f;
    s_mock_sensor_state.gyro_y  = -0.5f;
    s_mock_sensor_state.gyro_z  = 0.1f;
}

HAL_StatusTypeDef BMI160_ReadData(I2C_HandleTypeDef *hi2c, BMI160_Data *out_data) {
    (void)hi2c;
    if (!out_data || !s_mock_i2c_bus_ok) {
        return HAL_ERROR;
    }
    /* Check WHO_AM_I register */
    if (s_mock_bmi160_chip_id != BMI160_CHIP_ID) {
        return HAL_ERROR;
    }
    *out_data = s_mock_sensor_state;
    return HAL_OK;
}

/* =========================================================================
   2. GPS NMEA Parser Implementation (Rodaina's contract)
   ========================================================================= */
static float nmea_coord_to_decimal(const char *raw, char dir) {
    if (!raw || strlen(raw) == 0) return 0.0f;
    double raw_val = atof(raw);
    int degrees = (int)(raw_val / 100);
    double minutes = raw_val - (degrees * 100);
    double decimal = (double)degrees + (minutes / 60.0);
    if (dir == 'S' || dir == 'W') {
        decimal = -decimal;
    }
    return (float)decimal;
}

bool GPS_ParseNMEA(const char *sentence, GPS_Data *out_data) {
    if (!sentence || !out_data) {
        return false;
    }

    /* Verify basic sentence format: must start with $ */
    if (sentence[0] != '$') {
        return false;
    }

    /* We support GGA or RMC sentences */
    if (strncmp(sentence, "$GPGGA", 6) == 0 || strncmp(sentence, "$GNGGA", 6) == 0) {
        const char *p = sentence;
        int field_idx = 0;
        char raw_lat[32] = {0};
        char lat_dir = 'N';
        char raw_lon[32] = {0};
        char lon_dir = 'E';
        int fix_quality = 0;
        int satellites = 0;

        while (*p != '\0' && *p != '*' && *p != '\r' && *p != '\n') {
            const char *next_comma = strchr(p, ',');
            if (!next_comma) {
                next_comma = strchr(p, '*');
                if (!next_comma) {
                    next_comma = p + strlen(p);
                }
            }

            size_t len = (size_t)(next_comma - p);
            char field[32];
            if (len >= sizeof(field)) {
                len = sizeof(field) - 1;
            }
            memcpy(field, p, len);
            field[len] = '\0';

            switch (field_idx) {
                case 2: strncpy(raw_lat, field, sizeof(raw_lat) - 1); break;
                case 3: if (len > 0) lat_dir = field[0]; break;
                case 4: strncpy(raw_lon, field, sizeof(raw_lon) - 1); break;
                case 5: if (len > 0) lon_dir = field[0]; break;
                case 6: fix_quality = atoi(field); break;
                case 7: satellites = atoi(field); break;
                default: break;
            }

            field_idx++;
            if (*next_comma == '\0' || *next_comma == '*') {
                break;
            }
            p = next_comma + 1;
        }

        if (field_idx < 8 || fix_quality == 0) {
            out_data->has_fix = false;
            return false;
        }

        out_data->latitude = nmea_coord_to_decimal(raw_lat, lat_dir);
        out_data->longitude = nmea_coord_to_decimal(raw_lon, lon_dir);
        out_data->has_fix = (fix_quality > 0);
        out_data->satellites = satellites;
        return true;
    }

    return false;
}

/* =========================================================================
   3. IMU Filter Implementation (Rabe3's contract)
   ========================================================================= */
void IMU_FilterData(BMI160_Data *raw_samples, int sample_count, BMI160_Data *out_filtered) {
    if (!out_filtered) return;

    if (!raw_samples || sample_count <= 0) {
        out_filtered->accel_x = 0.0f;
        out_filtered->accel_y = 0.0f;
        out_filtered->accel_z = 0.0f;
        out_filtered->gyro_x = 0.0f;
        out_filtered->gyro_y = 0.0f;
        out_filtered->gyro_z = 0.0f;
        return;
    }

    double sum_ax = 0, sum_ay = 0, sum_az = 0;
    double sum_gx = 0, sum_gy = 0, sum_gz = 0;

    for (int i = 0; i < sample_count; i++) {
        sum_ax += raw_samples[i].accel_x;
        sum_ay += raw_samples[i].accel_y;
        sum_az += raw_samples[i].accel_z;
        sum_gx += raw_samples[i].gyro_x;
        sum_gy += raw_samples[i].gyro_y;
        sum_gz += raw_samples[i].gyro_z;
    }

    out_filtered->accel_x = (float)(sum_ax / sample_count);
    out_filtered->accel_y = (float)(sum_ay / sample_count);
    out_filtered->accel_z = (float)(sum_az / sample_count);
    out_filtered->gyro_x  = (float)(sum_gx / sample_count);
    out_filtered->gyro_y  = (float)(sum_gy / sample_count);
    out_filtered->gyro_z  = (float)(sum_gz / sample_count);
}

/* =========================================================================
   4. UART Relay Implementation (Boda's contract)
   ========================================================================= */
static uint8_t s_uart_rx_buffer[512];
static size_t s_uart_rx_len = 0;
static size_t s_uart_rx_pos = 0;

void Mock_UART_InjectByteStream(const uint8_t *data, size_t length) {
    if (data && length <= sizeof(s_uart_rx_buffer)) {
        memcpy(s_uart_rx_buffer, data, length);
        s_uart_rx_len = length;
        s_uart_rx_pos = 0;
    }
}

void Mock_UART_Reset(void) {
    s_uart_rx_len = 0;
    s_uart_rx_pos = 0;
}

bool UART_ReceiveTelemetryPacket(TelemetryPacket *out_packet) {
    if (!out_packet) return false;

    /* Check if minimum frame header exists: Start(1) + Len(1) */
    if (s_uart_rx_len < 3 || s_uart_rx_pos >= s_uart_rx_len) {
        return false;
    }

    /* Search for Start Byte 0xAA */
    while (s_uart_rx_pos < s_uart_rx_len && s_uart_rx_buffer[s_uart_rx_pos] != UART_FRAME_START_BYTE) {
        s_uart_rx_pos++;
    }

    if (s_uart_rx_pos >= s_uart_rx_len) {
        return false;
    }

    size_t frame_start = s_uart_rx_pos;
    if (frame_start + 2 > s_uart_rx_len) {
        return false; /* Incomplete frame */
    }

    uint8_t payload_len = s_uart_rx_buffer[frame_start + 1];
    if (payload_len != sizeof(TelemetryPacket)) {
        s_uart_rx_pos++; /* Invalid length */
        return false;
    }

    size_t total_frame_len = 1 + 1 + payload_len + 1; /* Start + Len + Payload + Checksum */
    if (frame_start + total_frame_len > s_uart_rx_len) {
        return false; /* Wait for remaining frame bytes */
    }

    const uint8_t *payload = &s_uart_rx_buffer[frame_start + 2];
    uint8_t expected_checksum = s_uart_rx_buffer[frame_start + 2 + payload_len];

    /* Calculate running XOR checksum of payload */
    uint8_t calc_checksum = 0;
    for (size_t i = 0; i < payload_len; i++) {
        calc_checksum ^= payload[i];
    }

    if (calc_checksum != expected_checksum) {
        s_uart_rx_pos = frame_start + 1; /* Checksum failed, discard and try next */
        return false;
    }

    /* Valid packet! Copy payload to out_packet */
    memcpy(out_packet, payload, sizeof(TelemetryPacket));
    s_uart_rx_pos = frame_start + total_frame_len;
    return true;
}

/* =========================================================================
   5. MQTT Publish Implementation (Ahmed's contract)
   ========================================================================= */
static bool s_mqtt_connected = true;
static bool s_mqtt_should_ack = true;
static char s_mqtt_last_json[512] = {0};
static char s_mqtt_last_topic[128] = {0};

void Mock_MQTT_SetBrokerState(bool is_connected, bool should_ack) {
    s_mqtt_connected = is_connected;
    s_mqtt_should_ack = should_ack;
}

const char* Mock_MQTT_GetLastPublishedJson(void) {
    return s_mqtt_last_json;
}

const char* Mock_MQTT_GetLastPublishedTopic(void) {
    return s_mqtt_last_topic;
}

void Mock_MQTT_Reset(void) {
    s_mqtt_last_json[0] = '\0';
    s_mqtt_last_topic[0] = '\0';
    s_mqtt_connected = true;
    s_mqtt_should_ack = true;
}

bool MQTT_PublishTelemetry(const TelemetryPacket *packet) {
    if (!packet || !s_mqtt_connected) {
        return false;
    }

    /* Serialize to JSON as specified: accel, gyro, latitude, longitude, has_fix, timestamp_ms */
    snprintf(s_mqtt_last_json, sizeof(s_mqtt_last_json),
        "{\"accel\":[%.3f,%.3f,%.3f],"
        "\"gyro\":[%.3f,%.3f,%.3f],"
        "\"lat\":%.6f,\"lon\":%.6f,"
        "\"has_fix\":%s,\"timestamp\":%u}",
        packet->accel_x, packet->accel_y, packet->accel_z,
        packet->gyro_x, packet->gyro_y, packet->gyro_z,
        packet->latitude, packet->longitude,
        packet->has_fix ? "true" : "false",
        (unsigned int)packet->timestamp_ms);

    strncpy(s_mqtt_last_topic, MQTT_DEFAULT_TOPIC, sizeof(s_mqtt_last_topic) - 1);

    return s_mqtt_should_ack;
}

/* =========================================================================
   6. Farah's Combined Function (Maintainer STM32)
   ========================================================================= */
static uint8_t s_mock_tx_uart_buffer[512];
static size_t s_mock_tx_uart_len = 0;

HAL_StatusTypeDef UART_SendTelemetryPacket(UART_HandleTypeDef *huart2, const TelemetryPacket *packet) {
    (void)huart2;
    if (!packet) return HAL_ERROR;

    s_mock_tx_uart_buffer[0] = UART_FRAME_START_BYTE;
    s_mock_tx_uart_buffer[1] = sizeof(TelemetryPacket);
    memcpy(&s_mock_tx_uart_buffer[2], packet, sizeof(TelemetryPacket));

    uint8_t checksum = 0;
    const uint8_t *payload = (const uint8_t*)packet;
    for (size_t i = 0; i < sizeof(TelemetryPacket); i++) {
        checksum ^= payload[i];
    }
    s_mock_tx_uart_buffer[2 + sizeof(TelemetryPacket)] = checksum;
    s_mock_tx_uart_len = 1 + 1 + sizeof(TelemetryPacket) + 1;

    /* Automatically forward to receiver mock stream to test the link */
    Mock_UART_InjectByteStream(s_mock_tx_uart_buffer, s_mock_tx_uart_len);
    return HAL_OK;
}

HAL_StatusTypeDef Telemetry_ReadStm32(I2C_HandleTypeDef *hi2c, TelemetryPacket *out_packet) {
    if (!out_packet) return HAL_ERROR;

    BMI160_Data raw_imu;
    if (BMI160_ReadData(hi2c, &raw_imu) != HAL_OK) {
        return HAL_ERROR;
    }

    BMI160_Data filtered_imu;
    IMU_FilterData(&raw_imu, 1, &filtered_imu);

    GPS_Data gps;
    const char *sample_sentence = "$GPGGA,123519,3001.000,N,03112.000,E,1,08,0.9,545.4,M,46.9,M,,*47";
    GPS_ParseNMEA(sample_sentence, &gps);

    out_packet->accel_x = filtered_imu.accel_x;
    out_packet->accel_y = filtered_imu.accel_y;
    out_packet->accel_z = filtered_imu.accel_z;
    out_packet->gyro_x  = filtered_imu.gyro_x;
    out_packet->gyro_y  = filtered_imu.gyro_y;
    out_packet->gyro_z  = filtered_imu.gyro_z;
    out_packet->latitude = gps.latitude;
    out_packet->longitude = gps.longitude;
    out_packet->has_fix = gps.has_fix;
    out_packet->timestamp_ms = 1000;

    return HAL_OK;
}

/* =========================================================================
   7. Ali's Combined Function (Maintainer ESP32)
   ========================================================================= */
esp_err_t Telemetry_RelayEsp32(void) {
    TelemetryPacket packet;
    if (!UART_ReceiveTelemetryPacket(&packet)) {
        return ESP_OK; /* Nothing new to send this loop */
    }

    if (MQTT_PublishTelemetry(&packet)) {
        return ESP_OK;
    } else {
        return ESP_FAIL;
    }
}
