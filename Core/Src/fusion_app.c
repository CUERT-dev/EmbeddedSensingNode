#include "fusion_app.h"
#include "main.h"
#include "sensor_state.h"
#include <math.h>

#define FUSION_CALIB_SAMPLES 50U
#define FUSION_CALIB_ACCEL_MIN_MPS2 7.5f
#define FUSION_CALIB_ACCEL_MAX_MPS2 12.5f
#define FUSION_CALIB_GYRO_MAX_RAD_S 0.30f
#define FUSION_FRAME_ACCEL_MIN_MPS2 5.0f
#define FUSION_FRAME_ACCEL_MAX_MPS2 15.0f
#define FUSION_IMU_TIMEOUT_MS 100U
#define FUSION_GNSS_TIMEOUT_MS 500U
#define FUSION_DT_MAX_S 0.1f
#define FUSION_ACCEL_LIMIT_MPS2 40.0f
#define FUSION_STUCK_EPS 1e-4f
#define FUSION_ZUPT_ACCEL_MPS2 0.35f
#define FUSION_ZUPT_GYRO_RAD_S 0.08f
#define FUSION_WAKE_ACCEL_MPS2 0.50f
#define FUSION_WAKE_GYRO_ACCEL_MPS2 0.20f
#define FUSION_WAKE_GYRO_RAD_S 0.15f
#define FUSION_ZUPT_TICKS 10U
#define FUSION_WAKE_TICKS 5U
#define FUSION_ACCEL_DEADBAND_MPS2 0.10f
#define FUSION_GNSS_ALPHA 0.15f
#define FUSION_SPEED_MAX_MPS 50.0f

static uint32_t last_ms;
static uint32_t last_imu_seq;
static uint32_t last_imu_change_ms;
static uint8_t has_last_ms;
static uint8_t has_imu_seq;

static uint32_t calib_count;
static float bias_ax, bias_ay, bias_az;
static float bias_gx, bias_gy, bias_gz;

static float vx, vy;
static float v_fused;
static float prev_v_fused;
static float distance_m;
static uint8_t stationary = 1U;
static uint8_t zupt_count;
static uint8_t wake_count;

static uint8_t imu_is_healthy(const IMU_State *imu, uint32_t now)
{
    float ax = imu->accel_mps2[0];
    float ay = imu->accel_mps2[1];
    float az = imu->accel_mps2[2];

    if (imu->stamp.valid == 0U || (now - imu->stamp.timestamp_ms) > FUSION_IMU_TIMEOUT_MS) {
        return 0U;
    }
    if (fabsf(ax) > FUSION_ACCEL_LIMIT_MPS2 || fabsf(ay) > FUSION_ACCEL_LIMIT_MPS2 ||
        fabsf(az) > FUSION_ACCEL_LIMIT_MPS2) {
        return 0U;
    }
    if (fabsf(ax - ay) < FUSION_STUCK_EPS && fabsf(ay - az) < FUSION_STUCK_EPS) {
        return 0U;
    }
    if (has_imu_seq == 0U || imu->stamp.sequence != last_imu_seq) {
        last_imu_seq = imu->stamp.sequence;
        last_imu_change_ms = now;
        has_imu_seq = 1U;
    } else if ((now - last_imu_change_ms) > FUSION_IMU_TIMEOUT_MS) {
        return 0U;
    }
    return 1U;
}

static uint8_t gnss_is_healthy(const GNSS_State *gnss, uint32_t now)
{
    if (gnss->stamp.valid == 0U || gnss->fix_quality == 0U) {
        return 0U;
    }
    if ((now - gnss->stamp.timestamp_ms) > FUSION_GNSS_TIMEOUT_MS) {
        return 0U;
    }
    return 1U;
}

void Fusion_App_Init(void)
{
    last_ms = HAL_GetTick();
    has_last_ms = 1U;
    has_imu_seq = 0U;
    calib_count = 0U;
    bias_ax = bias_ay = bias_az = 0.0f;
    bias_gx = bias_gy = bias_gz = 0.0f;
    vx = vy = 0.0f;
    v_fused = 0.0f;
    prev_v_fused = 0.0f;
    distance_m = 0.0f;
    stationary = 1U;
    zupt_count = 0U;
    wake_count = 0U;
}

void Fusion_App_Process(void)
{
    uint32_t now = HAL_GetTick();
    float dt = 0.0f;
    IMU_State imu = SensorState_ReadIMU();
    GNSS_State gnss = SensorState_ReadGNSS();
    uint8_t imu_ok = imu_is_healthy(&imu, now);
    uint8_t gnss_ok = gnss_is_healthy(&gnss, now);
    float imu_vel = 0.0f;
    Fusion_State out = {0};

    if (has_last_ms != 0U) {
        dt = (float)(now - last_ms) * 0.001f;
        if (dt > FUSION_DT_MAX_S) {
            dt = FUSION_DT_MAX_S;
        }
    }
    last_ms = now;
    has_last_ms = 1U;

    if (imu_ok != 0U && calib_count < FUSION_CALIB_SAMPLES) {
        float raw_ax = imu.accel_mps2[0];
        float raw_ay = imu.accel_mps2[1];
        float raw_az = imu.accel_mps2[2];
        float raw_gx = imu.gyro_rad_s[0];
        float raw_gy = imu.gyro_rad_s[1];
        float raw_gz = imu.gyro_rad_s[2];
        float raw_a_mag = sqrtf(raw_ax * raw_ax + raw_ay * raw_ay + raw_az * raw_az);
        float raw_g_mag = sqrtf(raw_gx * raw_gx + raw_gy * raw_gy + raw_gz * raw_gz);

        if (raw_a_mag >= FUSION_CALIB_ACCEL_MIN_MPS2 && raw_a_mag <= FUSION_CALIB_ACCEL_MAX_MPS2 &&
            raw_g_mag <= FUSION_CALIB_GYRO_MAX_RAD_S) {
            bias_ax += raw_ax;
            bias_ay += raw_ay;
            bias_az += raw_az;
            bias_gx += raw_gx;
            bias_gy += raw_gy;
            bias_gz += raw_gz;
            calib_count++;
            if (calib_count == FUSION_CALIB_SAMPLES) {
                float inv = 1.0f / (float)FUSION_CALIB_SAMPLES;
                bias_ax *= inv;
                bias_ay *= inv;
                bias_az *= inv;
                bias_gx *= inv;
                bias_gy *= inv;
                bias_gz *= inv;
                stationary = 1U;
                zupt_count = FUSION_ZUPT_TICKS;
                wake_count = 0U;
            }
        }
        imu_ok = 0U;
    }

    if (imu_ok != 0U) {
        float raw_ax = imu.accel_mps2[0];
        float raw_ay = imu.accel_mps2[1];
        float raw_az = imu.accel_mps2[2];
        float raw_a_mag = sqrtf(raw_ax * raw_ax + raw_ay * raw_ay + raw_az * raw_az);

        if (raw_a_mag < FUSION_FRAME_ACCEL_MIN_MPS2 || raw_a_mag > FUSION_FRAME_ACCEL_MAX_MPS2) {
            imu_vel = sqrtf(vx * vx + vy * vy);
            if (stationary != 0U) {
                imu_vel = 0.0f;
                v_fused = 0.0f;
            } else if (gnss_ok != 0U) {
                v_fused = (1.0f - FUSION_GNSS_ALPHA) * imu_vel + FUSION_GNSS_ALPHA * gnss.speed_mps;
            } else {
                v_fused = imu_vel;
            }
        } else {
            float ax = raw_ax - bias_ax;
            float ay = raw_ay - bias_ay;
            float az = raw_az - bias_az;
            float gx = imu.gyro_rad_s[0] - bias_gx;
            float gy = imu.gyro_rad_s[1] - bias_gy;
            float gz = imu.gyro_rad_s[2] - bias_gz;
            float a_mag = sqrtf(ax * ax + ay * ay + az * az);
            float g_mag = sqrtf(gx * gx + gy * gy + gz * gz);

            if (a_mag < FUSION_ZUPT_ACCEL_MPS2 &&
                (g_mag < FUSION_ZUPT_GYRO_RAD_S || (gnss_ok != 0U && gnss.speed_mps < 0.05f))) {
                wake_count = 0U;
                if (zupt_count < FUSION_ZUPT_TICKS) {
                    zupt_count++;
                }
                if (zupt_count >= FUSION_ZUPT_TICKS) {
                    stationary = 1U;
                }
            } else if (a_mag > FUSION_WAKE_ACCEL_MPS2 ||
                       (a_mag > FUSION_WAKE_GYRO_ACCEL_MPS2 && g_mag > FUSION_WAKE_GYRO_RAD_S)) {
                zupt_count = 0U;
                if (wake_count < FUSION_WAKE_TICKS) {
                    wake_count++;
                }
                if (wake_count >= FUSION_WAKE_TICKS) {
                    stationary = 0U;
                }
            } else {
                wake_count = 0U;
            }

            if (stationary != 0U) {
                vx = 0.0f;
                vy = 0.0f;
                imu_vel = 0.0f;
                v_fused = 0.0f;
            } else {
                float ax_i = (fabsf(ax) > FUSION_ACCEL_DEADBAND_MPS2) ? ax : 0.0f;
                float ay_i = (fabsf(ay) > FUSION_ACCEL_DEADBAND_MPS2) ? ay : 0.0f;
                vx += ax_i * dt;
                vy += ay_i * dt;
                imu_vel = sqrtf(vx * vx + vy * vy);
                if (imu_vel > FUSION_SPEED_MAX_MPS) {
                    float s = FUSION_SPEED_MAX_MPS / imu_vel;
                    vx *= s;
                    vy *= s;
                    imu_vel = FUSION_SPEED_MAX_MPS;
                }
                if (gnss_ok != 0U) {
                    v_fused =
                        (1.0f - FUSION_GNSS_ALPHA) * imu_vel + FUSION_GNSS_ALPHA * gnss.speed_mps;
                    if (imu_vel > 0.001f) {
                        float corr = v_fused / imu_vel;
                        vx *= corr;
                        vy *= corr;
                    }
                } else {
                    v_fused = imu_vel;
                }
            }
        }
    } else {
        vx = 0.0f;
        vy = 0.0f;
        imu_vel = 0.0f;
        stationary = 0U;
        zupt_count = 0U;
        wake_count = 0U;
        v_fused = (gnss_ok != 0U) ? gnss.speed_mps : 0.0f;
    }

    if (imu_ok != 0U || gnss_ok != 0U) {
        if (dt > 0.0f) {
            distance_m += 0.5f * (prev_v_fused + v_fused) * dt;
        }
        prev_v_fused = v_fused;
        out.stamp = SensorState_Stamp(1U);
    } else {
        prev_v_fused = 0.0f;
        out.stamp = SensorState_Stamp(0U);
    }

    out.velocity_mps = v_fused;
    out.imu_velocity_mps = imu_vel;
    out.distance_m = distance_m;
    out.imu_ok = imu_ok;
    out.gnss_ok = gnss_ok;
    out.stationary = stationary;
    SensorState_WriteFusion(out);
}