/*
 * API_IMU.h
 *
 *  Created on: Nov 26, 2025
 *  Author: archlinux, Yousef Khaled, Rodaina Ahmed
 */
#ifndef API_IMU_H
#define API_IMU_H

#include "mpu.h" 		// Assumes this provides MPU_ReadGyro etc.
#include "main.h"
#include "UART_PRINT.h"
#include <stdint.h>      	// Fixed-width types
#include <stdbool.h>     	// bool type
#include <string.h>
#include <stdio.h>
#include "kalman_filter.h"

//============ Constants ==========

#define IMU_API_DEBUG 	0 	// 1 debug else no serial
#define IMU_API_METRIC 	0 	// 1 print else no serial
#define ERROR_VALUE		(-100)

// defines
#define CALIB_SAMPLES  (100) //number of calibration samples
#define MAX_IMU_Update_Rate 1 	// 1000Hz
#define MIN_IMU_Update_Rate 5 	// 500Hz


// Convert average raw count (LSB) to degrees per second (dps)
#define SENSITIVITY_500DPS  (65.5f)
#define ACCEL_SCALE			(16384.0f)


//============ Configurable ==========
#define IMU_Update_Rate MAX_IMU_Update_Rate

// ---------------------------
// External Global Variables (Defined in API_IMU.cpp)
// ---------------------------
extern KalmanFilter kfAx, kfAy, kfAz;
extern KalmanFilter kfGx, kfGy, kfGz;
extern float bias_gx, bias_gy, bias_gz;
extern bool imu_fault;

#if IMU_API_METRIC == 1

	#define IMU_API_METRIC_PERIOD 	(5000)
	#define IMU_API_METRIC_DRIFT 	(60000)

	/*	Settle Time */
	#define SETTLE_IDLE      	0
	#define SETTLE_DETECTED  	1
	#define UNIT_STEP_VALUE		(200.0f)
	#define STABLE_VALUE  		(2.0f)



	typedef struct
	{

		/* TIMING */
		float latency_us;
		float sampling_rate;
		float jitter_ms;

		/* ACCURACY */
		float accel_error;
		float gyro_bias[3];

		/* NOISE */
		float gyro_rms_noise[3];

		/* STABILITY */
		float bias_drift;
		float temp_drift;

		/* DYNAMIC */
		float bandwidth;
		float settling_time;

		/* SYSTEM */
		float cpu_load;
		float recovery_time;
		float scale_factor_error;

		/* internal tracking */
		uint32_t samples;
		uint32_t dt_min;
		uint32_t dt_max;
		uint32_t last_time;

		/* Noise */
		float gyro_mean[3];
		float gyro_var[3];

		float accel_mean_mag;

		float prev_bias[3];
		uint32_t drift_timer;

		/* Settling Time */
		uint8_t settling_state;
		uint32_t settle_start;
		float settling_time_us;
	} IMU_Metrics;

	extern IMU_Metrics imu_metrics;
#endif

// ---------------------------
// Public API Functions
// ---------------------------

/**
 * @brief Initializes the MPU sensor, configures DLPF,
 * initializes all Kalman filters, and performs Gyro calibration.
 * @return void
 */
void API_IMU_init(void);

void API_IMU_wake_up(void);

// Warm Up
void MPU_Calibrate(void);


/**
 * @brief Reads raw data, applies EMA smoothing, subtracts bias,
 * applies Kalman filtering, and prints the filtered results.
 * @return acceleration in g, gyro in degree/second (dps)
 */
void API_IMU_read(float *ax_out, float *ay_out, float *az_out, float *gx_out, float *gy_out, float *gz_out);


bool API_IMU_isAlive();

#endif // API_IMU_H
