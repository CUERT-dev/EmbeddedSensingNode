	/*
 * kalman_filter.h
 *
 *  Created on: Nov 26, 2025
 *  Author: archlinux, A.Atta, Yousef Khaled, Rodaina Ahmed
 */

#ifndef KALMAN_FILTER_H_
#define KALMAN_FILTER_H_
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include "UART_PRINT.h"

// =========================================================
//           IMU KALMAN TUNING CONSTANTS
// =========================================================
// Adaptive deadband - increased to 1.5f to aggressively zero out the remaining transient spikes.

#define GYRO_DEADBAND  	(4.5f) // dps - the threshold to zero out small drift

/* Acceleration */
#define ACC_BASE_Q	   	(0.001f)
#define ACC_BASE_R	   	(0.05f)
#define ACC_BASE_P	   	(0.0f)
#define ACC_BASE_PZ	   	(1.0f)  // close to 1g)

/* Gyro */
#define GYRO_BASE_Q	   	(0.003f)
#define GYRO_BASE_R	   	(0.4f)
#define GYRO_BASE_P	   	(0.0f)

// =========================================================
//           GPS KALMAN TUNING CONSTANTS
// =========================================================

#define GPS_SPEED_DEADBAND_KMH (3.0f) //Km/h

// Klman Distance
// 1. Friction: How much velocity naturally decays per step (0.95 - 0.99)
//    Helps stop "ghost momentum" when you stop walking.
#define VELOCITY_DECAY      (0.97f)

// 2. Base Process Noise: Standard trust in the physics model GPS
#define BASE_Q              (0.005f)
#define BASE_P				(10.0f)
#define BASE_R				(3.0f)
#define BASE_Q_REDUCE		(10.0f)

// 3. Motion Threshold: Speed (m/s) below which we assume you are "Stationary"
//    0.5 m/s is roughly 1.8 km/h. Below this, we suppress noise aggressively.
#define MOTION_THRESHOLD_MS 		(0.5f)
#define HEAVY_VELOCITY_SMOOTHING	(0.05f)
#define MOTION_VELOCITY_SMOOTHING	(0.25f)

// Kalman Speed
#define SPEED_Q              (0.5f)
#define SPEED_R              (2.0f)
#define SPEED_INIT           (0.0f)



// Convert degrees -> meters (approx)
#define DEG2M_LAT   (111320.0f)
#define DEG2M_LON(lat) (111320.0f * cosf((lat) * 0.01745329252f))


typedef struct {
    float Q;   // Process noise covariance
    float R;   // Measurement noise covariance
    float P;   // Estimation error covariance
    float K;   // Kalman gain
    float X;   // Estimated value
} KalmanFilter;


typedef struct {
    float lat;     // estimated latitude
    float lon;     // estimated longitude
    float vlat;    // velocity component
    float vlon;    // velocity component

    float P[4][4]; // covariance matrix
    float Q;       // process noise
    float R;       // GPS measurement noise (meters)

    bool initialized;

} GPSKalman;

void GPSKalman_Init(GPSKalman *kf, float lat0, float lon0);
void GPSKalman_Update(GPSKalman *kf, float lat_meas, float lon_meas, float dt);

void Kalman_Init(KalmanFilter *kf, float q, float r, float initial_value);
float Kalman_Update(KalmanFilter *kf, float measurement);
float applyDeadband(float value, float threshold);
double applyDeadbandDouble(double value, double threshold);
#endif



