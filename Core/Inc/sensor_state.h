#ifndef SENSOR_STATE_H
#define SENSOR_STATE_H
#include <stdint.h>
/* DWT cycle timestamps wrap; compare by unsigned subtraction within one wrap.
 * timestamp_ms supplements the cycle count for longer freshness checks. */
typedef struct {
    uint32_t cycles, timestamp_ms, sequence;
    uint8_t valid;
} SensorStamp;
typedef struct {
    SensorStamp stamp;
    float accel_mps2[3], gyro_rad_s[3];
} IMU_State;
typedef struct {
    SensorStamp stamp;
    int32_t magnetic_nt[3];
    uint8_t calibrated;
} Compass_State;
typedef struct {
    SensorStamp stamp;
    double latitude_deg, longitude_deg;
    float speed_mps, distance_m, course_deg, hdop;
    uint32_t utc;
    int16_t satellites;
    uint8_t fix_quality;
} GNSS_State;

typedef struct {
    SensorStamp stamp;
    float velocity_mps;
    float imu_velocity_mps;
    float distance_m;
    uint8_t imu_ok;
    uint8_t gnss_ok;
    uint8_t stationary;
} Fusion_State;

void SensorState_Init(void);
SensorStamp SensorState_Stamp(uint8_t valid);
#define DECLARE_STATE(name, type)                                                                  \
    void SensorState_Write##name(type value);                                                      \
    type SensorState_Read##name(void)
DECLARE_STATE(IMU, IMU_State);
DECLARE_STATE(Compass, Compass_State);
DECLARE_STATE(GNSS, GNSS_State);
DECLARE_STATE(Fusion, Fusion_State);
#endif
