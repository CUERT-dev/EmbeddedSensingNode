#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float accel_x, accel_y, accel_z;
    float gyro_x, gyro_y, gyro_z;
    float latitude;
    float longitude;
    bool has_fix;
    uint32_t timestamp_ms;
} TelemetryPacket;

#ifdef __cplusplus
}
#endif

#endif /* TELEMETRY_H */
