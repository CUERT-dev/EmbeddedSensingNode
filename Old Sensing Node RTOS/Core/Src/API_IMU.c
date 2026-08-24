#include "API_IMU.h"

// ---------------------------
// Global Variable Definitions
// ---------------------------
KalmanFilter kfAx, kfAy, kfAz;
KalmanFilter kfGx, kfGy, kfGz;
float bias_gx = 0, bias_gy = 0, bias_gz = 0;
bool imu_fault = false;
//static uint8_t boot_count = 0;

// Handlers
extern I2C_HandleTypeDef hi2c1;
extern UART_HandleTypeDef huart2;

#if IMU_API_METRIC == 1

	IMU_Metrics imu_metrics = {0};
#endif

// ---------------------------
// Public API Implementation
// ---------------------------

void MPU_Calibrate(void)
{
	#if MPU_DEBUG == 1
		uart_printf("Warming up sensor (0.1 sec)...\r\n");
	#endif

	/* Warm-up period */
	for (int i = 0; i < 10; i++)
	{
		int16_t dummy_gx, dummy_gy, dummy_gz;
		MPU_ReadGyro(&dummy_gx, &dummy_gy, &dummy_gz);
		HAL_Delay(10);
	}

	#if MPU_DEBUG == 1
		uart_printf("Calibrating gyro... KEEP MPU STILL\r\n");
	#endif

	int32_t bx = 0, by = 0, bz = 0;
	int16_t gx_raw, gy_raw, gz_raw;

	for (uint16_t i = 0; i < CALIB_SAMPLES; i++)
	{
		if (!MPU_ReadGyro(&gx_raw, &gy_raw, &gz_raw))
		{
			#if MPU_DEBUG == 1
				uart_printf("Gyro read failed during calibration!\r\n");
			#endif
			return;
		}

		bx += gx_raw;
		by += gy_raw;
		bz += gz_raw;

		HAL_Delay(2);

	#if MPU_DEBUG == 1
		if (i % (CALIB_SAMPLES / 10) == 0)
			uart_printf(".");
	#endif
	}

	#if MPU_DEBUG == 1
		uart_printf("\r\n");
	#endif

	/* Compute average */
	float avg_bx = bx / (float)CALIB_SAMPLES;
	float avg_by = by / (float)CALIB_SAMPLES;
	float avg_bz = bz / (float)CALIB_SAMPLES;

	/* Convert to dps */
	bias_gx = avg_bx / SENSITIVITY_500DPS;
	bias_gy = avg_by / SENSITIVITY_500DPS;
	bias_gz = avg_bz / SENSITIVITY_500DPS;

	#if IMU_API_METRIC == 1

		imu_metrics.gyro_bias[0] = bias_gx;
		imu_metrics.gyro_bias[1] = bias_gy;
		imu_metrics.gyro_bias[2] = bias_gz;
	#endif

	#if MPU_DEBUG == 1
		uart_printf("Gyro bias (dps): %.4f, %.4f, %.4f\r\n",
					bias_gx, bias_gy, bias_gz);
		uart_printf("Calibration complete!\r\n");
	#endif
}

void API_IMU_init(void) {
	#if  MPU_DEBUG == 1
		uart_printf("MPU + Kalman Start");
	#endif

	// ---------------------------
	// Init Kalman Filters (ACCEL: Moderate Filter)
	// ---------------------------
	Kalman_Init(&kfAx, ACC_BASE_Q, ACC_BASE_R, ACC_BASE_P);
	Kalman_Init(&kfAy, ACC_BASE_Q, ACC_BASE_R, ACC_BASE_P);
	Kalman_Init(&kfAz, ACC_BASE_Q, ACC_BASE_R, ACC_BASE_PZ); // close to 1g

	// ---------------------------
	// Init Kalman Filters (GYRO: MAXIMUM RESPONSIVENESS - Q/R ratio approx 0.01)
	// Q = 0.001f (Trust in state, unchanged)
	// R = 0.10f (Measurement Noise drastically reduced to increase responsiveness/speed)
	// This makes the filter converge to the new measurement almost instantly, relying on the deadband for zeroing.
	// ---------------------------

    // ---------------------------
    // GYRO (balanced: smooth + responsive)
    // ---------------------------
    // Stronger smoothing for gyro
	Kalman_Init(&kfGx, GYRO_BASE_Q, GYRO_BASE_R, GYRO_BASE_P);
    Kalman_Init(&kfGy, GYRO_BASE_Q, GYRO_BASE_R, GYRO_BASE_P);
    Kalman_Init(&kfGz, GYRO_BASE_Q, GYRO_BASE_R, GYRO_BASE_P);

    // ---------------------------
    // Init MPU (DLPF is configured inside MPU_Init)
    // ---------------------------
    uint8_t mpu_init_flag = false;
    mpu_init_flag= MPU_Init();

    MPU_Calibrate();

    if (!mpu_init_flag) {
    	#if  MPU_DEBUG == 1
        	uart_printf("MPU Init Failed");
      	#endif
        return;
   }

	#if IMU_API_METRIC == 1
		CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
		DWT->CYCCNT = 0;
		DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
		imu_metrics.samples = 0;
		imu_metrics.dt_min = 100000;
		imu_metrics.dt_max = 0;
		imu_metrics.settling_time_us = 0; //initial value

	#endif
}

void API_IMU_wake_up(void) {
#if MPU_DEBUG
  uart_printf("MPU recover");
#endif

  // Only wake clock domain
  MPU_WakeUp();
  HAL_Delay(10);

  // Re-apply critical registers ONLY
  /* 4. Gyroscope: ±500 dps, low pass */
  IMU_writeReg(CONFIG, MPU_GYRO_DLPF_5HZ);
  IMU_writeReg(GYRO_CONFIG, MPU_GYRO_FS_500DPS);

  /* 3. Accelerometer: ±2g, low noise */
  IMU_writeReg(ACCEL_CONFIG, MPU_ACCEL_FS_2G);
  IMU_writeReg(ACCEL_CONFIG_2, MPU_ACCEL_DLPF_5HZ);


  HAL_Delay(10);

}
// -------------------------------------------
void API_IMU_read(float *ax_out, float *ay_out, float *az_out,
                  float *gx_out, float *gy_out, float *gz_out) {

	  int16_t axRaw, ayRaw, azRaw;
	  int16_t gxRaw, gyRaw, gzRaw;

	if (!MPU_ReadAccel(&axRaw, &ayRaw, &azRaw) ||
		!MPU_ReadGyro(&gxRaw, &gyRaw, &gzRaw)) {
			*ax_out = ERROR_VALUE; //error value
		  	*ay_out = ERROR_VALUE;
		    *az_out = ERROR_VALUE;
		    *gx_out = ERROR_VALUE;
		    *gy_out = ERROR_VALUE;
		    *gz_out = ERROR_VALUE;
	#if  MPU_DEBUG == 1
		uart_printf("IMU Disconnected - Attempting Recover...\n");
	#endif
		//MPU_wire_begin_if_needed(); // restart I2C
		imu_fault = true;
		return;
	}

	#if IMU_API_METRIC == 1

		  uint32_t cycle_start = DWT->CYCCNT; 		//Latency Start
		  imu_metrics.last_time = HAL_GetTick(); 	//Jitter Start

	#endif

	// ---------------------------
	// Convert to physical units
	// ---------------------------
	// Accel: ±2g scale (16384 LSB/g)
	float ax = axRaw / ACCEL_SCALE;
	float ay = ayRaw / ACCEL_SCALE;
	float az = azRaw / ACCEL_SCALE;

	// Gyro: ±500 dps scale (65.5 LSB/(deg/sec))
	float gx = gxRaw / SENSITIVITY_500DPS;
	float gy = gyRaw / SENSITIVITY_500DPS;
	float gz = gzRaw / SENSITIVITY_500DPS;

	// ---------------------------
	// Subtract gyro bias (values are now in dps)
	// ---------------------------
	gx -= bias_gx;
	gy -= bias_gy;
	gz -= bias_gz;

	// ---------------------------
	// Kalman filtering (single stage - clean and effective)
	// ---------------------------
	ax = Kalman_Update(&kfAx, ax);
	ay = Kalman_Update(&kfAy, ay);
	az = Kalman_Update(&kfAz, az);

	gx = Kalman_Update(&kfGx, gx);
	gy = Kalman_Update(&kfGy, gy);
	gz = Kalman_Update(&kfGz, gz);

	// ---------------------------
	// Apply deadband to zero out small residual drift
	// ---------------------------
	gx = applyDeadband(gx, GYRO_DEADBAND);
	gy = applyDeadband(gy, GYRO_DEADBAND);
	gz = applyDeadband(gz, GYRO_DEADBAND);

	// ---------------------------
	// Write results to output pointers (with sign correction)
	// The final output is inverted to match expected coordinate system/orientation.
	// ---------------------------

	// Output
	*ax_out = -ax;
	*ay_out = -ay;
	*az_out = -az;
	*gx_out = gx;
	*gy_out = gy;
	*gz_out = gz;

	#if IMU_API_METRIC == 1

	 	 uint32_t cycles = DWT->CYCCNT - cycle_start; // Latency End
	 	float g_abs = fabsf(gx) + fabsf(gy) + fabsf(gz);

	 	/* STEP DETECTION */
	 	if(imu_metrics.settling_state == SETTLE_IDLE)
	 	{
	 	    if(g_abs > UNIT_STEP_VALUE) // large rotation detected
	 	    {
	 	        imu_metrics.settle_start = DWT->CYCCNT;
	 	        imu_metrics.settling_state = SETTLE_DETECTED;
	 	    }
	 	}

	 	/* WAIT UNTIL SENSOR STABILIZES */
	 	else if(imu_metrics.settling_state == SETTLE_DETECTED)
	 	{
	 	    if(g_abs < STABLE_VALUE) // near zero again
	 	    {
	 	    	uint32_t cycles = DWT->CYCCNT - imu_metrics.settle_start;

	 	    	imu_metrics.settling_time_us =
	 	    		 	                cycles / (SystemCoreClock / 1000000.0f);

	 	    	imu_metrics.settling_state = SETTLE_IDLE;

	 	    }
	 	    else
	 	    {
	 	        // waiting for stablizing
	 	    }
	 	}
	#endif


	// -------------------------------------------
	// Safe timed debug print (500ms interval)
	// -------------------------------------------
	#if IMU_API_DEBUG == 1
		static uint32_t lastPrint = 0;
			   uint32_t now_debug = HAL_GetTick();
		if (now_debug - lastPrint >= 500) {
			lastPrint = now_debug;

			uart_printf(
			  "Accel: %.2f %.2f %.2f g | Gyro: %.2f %.2f %.2f dps\r\n",
			  *ax_out, *ay_out, *az_out,
			  *gx_out, *gy_out, *gz_out
			);
			/*
			uart_printf("Gyro bias (dps): %.4f, %.4f, %.4f\r\n",
							 bias_gx, bias_gy, bias_gz);
			*/


		}
	#endif

	#if IMU_API_METRIC == 1

	    /* ================= TIMING ================= */

	    uint32_t now_metric = HAL_GetTick();
	    uint32_t dt = now_metric - imu_metrics.last_time;

	    imu_metrics.last_time = now_metric;

	    if(dt < imu_metrics.dt_min) imu_metrics.dt_min = dt;
	    if(dt > imu_metrics.dt_max) imu_metrics.dt_max = dt;

	    imu_metrics.samples++;

	    imu_metrics.jitter_ms = imu_metrics.dt_max - imu_metrics.dt_min;

	    if(dt > 0)
	        imu_metrics.sampling_rate = 1000.0f / dt;

	    /* latency */
	    float latency_us = cycles / (SystemCoreClock / 1000000.0f);
	    imu_metrics.latency_us = latency_us;

	    /* ================= NOISE ================= */

	    float alpha = 1.0f / imu_metrics.samples;

	    imu_metrics.gyro_mean[0] += alpha*(gx - imu_metrics.gyro_mean[0]);
	    imu_metrics.gyro_mean[1] += alpha*(gy - imu_metrics.gyro_mean[1]);
	    imu_metrics.gyro_mean[2] += alpha*(gz - imu_metrics.gyro_mean[2]);

	    imu_metrics.gyro_var[0] += alpha*((gx-imu_metrics.gyro_mean[0])*(gx-imu_metrics.gyro_mean[0]) - imu_metrics.gyro_var[0]);
	    imu_metrics.gyro_var[1] += alpha*((gy-imu_metrics.gyro_mean[1])*(gy-imu_metrics.gyro_mean[1]) - imu_metrics.gyro_var[1]);
	    imu_metrics.gyro_var[2] += alpha*((gz-imu_metrics.gyro_mean[2])*(gz-imu_metrics.gyro_mean[2]) - imu_metrics.gyro_var[2]);

	    imu_metrics.gyro_rms_noise[0] = sqrtf(imu_metrics.gyro_var[0]);
	    imu_metrics.gyro_rms_noise[1] = sqrtf(imu_metrics.gyro_var[1]);
	    imu_metrics.gyro_rms_noise[2] = sqrtf(imu_metrics.gyro_var[2]);

	    /* ================= ACCURACY ================= */

	    float accel_mag = sqrtf(ax*ax + ay*ay + az*az);

	    imu_metrics.accel_mean_mag += alpha*(accel_mag - imu_metrics.accel_mean_mag);

	    imu_metrics.accel_error = fabsf(imu_metrics.accel_mean_mag - 1.0f);

	    imu_metrics.scale_factor_error = imu_metrics.accel_error * 100;

	    /* ================= DRIFT ================= */

	    if(now_metric - imu_metrics.drift_timer > IMU_API_METRIC_DRIFT)
	    {
	        float drift = fabsf(bias_gx - imu_metrics.prev_bias[0]);

	        imu_metrics.bias_drift = drift;

	        imu_metrics.prev_bias[0] = bias_gx;

	        imu_metrics.drift_timer = now_metric;
	    }

	    /* ================= CPU LOAD ================= */

	    imu_metrics.cpu_load = imu_metrics.latency_us / (IMU_Update_Rate * 10.0f); // us / ms ;

	    /* ================= BANDWIDTH ================= */

	    imu_metrics.bandwidth = MPU_BW;

	    static uint32_t lastPrint_metric = 0;

	    if(now_metric - lastPrint_metric > IMU_API_METRIC_PERIOD)
	    {

	        lastPrint_metric = now_metric;

	        uart_printf("\n===== IMU METRICS =====\n");

	        uart_printf("Latency: %.7f us\n",imu_metrics.latency_us);
	        uart_printf("Sampling rate: %.7f Hz\n",imu_metrics.sampling_rate);
	        uart_printf("Jitter: %.7f ms\n",imu_metrics.jitter_ms);

	        uart_printf("Accel error: %.7f g\n",imu_metrics.accel_error);

	        uart_printf("Gyro RMS noise: %.3f %.3f %.3f dps\n",
	                    imu_metrics.gyro_rms_noise[0],
	                    imu_metrics.gyro_rms_noise[1],
	                    imu_metrics.gyro_rms_noise[2]);

	        uart_printf("Gyro Bias (dps): %.4f, %.4f, %.4f\r\n",
	        		imu_metrics.gyro_bias[0], imu_metrics.gyro_bias[1], imu_metrics.gyro_bias[2]);

	        uart_printf("Settling time: %.7f us\n",
	                    imu_metrics.settling_time_us);

	        uart_printf("CPU load: %.7f %%\n",imu_metrics.cpu_load);

	        uart_printf("========================\n");
	    }
	#endif
}


bool API_IMU_isAlive() {
  uint8_t who;
  if (!MPU_ReadWhoAmI(&who)) return false;
#if  MPUTYPE == MPU6500
  return (who == WHO_AM_I1 || who == WHO_AM_I2 || who == WHO_AM_I3); // MPU variants
#elif MPUTYPE == MPU6050
  return (who == WHO_AM_I1); // MPU variants
#endif
}
