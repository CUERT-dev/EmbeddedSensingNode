#ifndef MQTT_PUBLISH_H
#define MQTT_PUBLISH_H

#include "telemetry.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MQTT_DEFAULT_TOPIC "cuert/sensing_node/telemetry"

/**
 * @brief Serializes TelemetryPacket to JSON and publishes to HiveMQ broker.
 * @param packet Pointer to const TelemetryPacket struct (read-only).
 * @return true if publish succeeded/acknowledged, false on failure or disconnected network.
 */
bool MQTT_PublishTelemetry(const TelemetryPacket *packet);

/* Testing / Mock Helper Functions */
void Mock_MQTT_SetBrokerState(bool is_connected, bool should_ack);
const char* Mock_MQTT_GetLastPublishedJson(void);
const char* Mock_MQTT_GetLastPublishedTopic(void);
void Mock_MQTT_Reset(void);

#ifdef __cplusplus
}
#endif

#endif /* MQTT_PUBLISH_H */
