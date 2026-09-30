#include "unity.h"
#include "mqtt_publish.h"
#include <string.h>



/**
 * @brief UT-007: Test MQTT publish serialization and broker dispatch.
 * Checks that JSON string contains accel, gyro, latitude, longitude, has_fix, timestamp_ms,
 * and publishes to the agreed topic "cuert/sensing_node/telemetry".
 */
void test_MQTT_Publish_ConnectedBroker_SerializesJsonAndSucceeds(void) {
    TelemetryPacket packet = {
        .accel_x = 0.05f, .accel_y = -0.10f, .accel_z = 0.98f,
        .gyro_x = 1.5f,   .gyro_y = 2.5f,   .gyro_z = -0.5f,
        .latitude = 30.0270f, .longitude = 31.2080f,
        .has_fix = true, .timestamp_ms = 12500
    };

    Mock_MQTT_SetBrokerState(true /* connected */, true /* should_ack */);

    bool result = MQTT_PublishTelemetry(&packet);

    TEST_ASSERT_TRUE_MESSAGE(result, "MQTT_PublishTelemetry should succeed when broker is connected");

    const char *payload = Mock_MQTT_GetLastPublishedJson();
    TEST_ASSERT_NOT_NULL(payload);

    /* Verify JSON fields */
    TEST_ASSERT_NOT_NULL_MESSAGE(strstr(payload, "\"accel\":"), "JSON missing 'accel' key");
    TEST_ASSERT_NOT_NULL_MESSAGE(strstr(payload, "\"gyro\":"), "JSON missing 'gyro' key");
    TEST_ASSERT_NOT_NULL_MESSAGE(strstr(payload, "\"lat\":"), "JSON missing 'lat' key");
    TEST_ASSERT_NOT_NULL_MESSAGE(strstr(payload, "\"lon\":"), "JSON missing 'lon' key");
    TEST_ASSERT_NOT_NULL_MESSAGE(strstr(payload, "\"has_fix\":true"), "JSON missing 'has_fix':true");
    TEST_ASSERT_NOT_NULL_MESSAGE(strstr(payload, "\"timestamp\":12500"), "JSON missing 'timestamp'");

    /* Verify topic */
    const char *topic = Mock_MQTT_GetLastPublishedTopic();
    TEST_ASSERT_EQUAL_STRING(MQTT_DEFAULT_TOPIC, topic);
}

/**
 * @brief Test failure reporting when MQTT broker is disconnected.
 */
void test_MQTT_Publish_DisconnectedBroker_ReturnsFalse(void) {
    TelemetryPacket packet = {0};
    Mock_MQTT_SetBrokerState(false /* disconnected */, false);

    bool result = MQTT_PublishTelemetry(&packet);

    TEST_ASSERT_FALSE_MESSAGE(result, "MQTT_PublishTelemetry should return false when disconnected");
}

/**
 * @brief Test NULL pointer safety.
 */
void test_MQTT_Publish_NullPointer_ReturnsFalse(void) {
    TEST_ASSERT_FALSE(MQTT_PublishTelemetry(NULL));
}
