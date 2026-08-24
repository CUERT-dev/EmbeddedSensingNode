/**
 * @file mpu6500.h
 * @brief MPU6500 accelerometer and gyroscope driver header
 * @details This header file contains the declarations and definitions for the
 *          MPU6500 accelerometer and gyroscope driver, supporting various
 *          operations.
 * @author Cengiz Sinan Kostakoglu, RODAINA AHMED ,YOUSEF KHALED
 * @version 1.0
 * @date 2026-02-16
 */

#ifndef MPU_H
#define MPU_H
#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#define MPU6050 0
#define MPU6500 1

#define MPUTYPE 		MPU6050		//MPU Hardware type
#define MPU_DEBUG 		0 	// 1 debug else no serial
#define MPU_MAX_DELAY 	100U
#define MPU_BW 			(5.0f)


#define MPU_ADDR      0x68U
#define MPU_I2C_ADDR  (MPU_ADDR << 1)
#define MPU_I2C_TIMEOUT_MS 8U

// Connections
//#define MPU6500_SDA      21
//#define MPU6500_SCL      22
//#define MPU6500_I2C_FREQ 100000UL  // instead of 400000


// Retry and timeout settings
#define I2C_TIMEOUT_MS   15
#define I2C_RETRY_COUNT  3

// I2C REGISTER MAP
#if  MPUTYPE == MPU6500

	#define WHO_AM_I1        0x75
	#define WHO_AM_I2        0x70
	#define WHO_AM_I3        0x71
#elif MPUTYPE == MPU6050
	#define WHO_AM_I1        0x68   // MPU6050 Default ID
	#define WHO_AM_I2        0x68
	#define WHO_AM_I3        0x68

#endif

#define PWR_MGMT_1      0x6B
#define ACCEL_CONFIG    0x1C
#define ACCEL_CONFIG_2  0x1D
#define GYRO_CONFIG     0x1B
#define CONFIG          0x1A
#define INT_PIN_CFG     0x37
#define ACCEL_XOUT_H    0x3B
#define GYRO_XOUT_H     0x43
#define TEMP_OUT_H      0x41

/* ================= MPU6500 Configuration Values ================= */

/* PWR_MGMT_1 values */
#define MPU_RESET_DEVICE        0x80U   // DEVICE_RESET = 1
#define MPU_CLK_PLL_XGYRO       0x01U   // CLKSEL = PLL with X gyro
#define MPU_SLEEP_ENABLE        0x40U   // SLEEP = 1

/* Accelerometer configuration */
#define MPU_ACCEL_FS_2G         0x00U   // ±2g full scale
#define MPU_ACCEL_DLPF_5HZ      0x06U   // Low-noise, ~5Hz bandwidth

/* Gyroscope configuration */
	#if  MPUTYPE == MPU6500
		#define MPU_GYRO_FS_500DPS      0x01U   // ±500 dps
	#elif MPUTYPE == MPU6050
		#define MPU_GYRO_FS_500DPS 		(1U << 3) 	// ±500 dps
    #endif
#define MPU_GYRO_DLPF_5HZ       0x06U   // ~5Hz bandwidth

/* Interrupt pin configuration */
#define MPU_INT_ACTIVE_HIGH     0x00U
#define MPU_INT_PUSH_PULL       0x00U
#define MPU_INT_LATCH_DISABLED  0x20U   // INT_RD_CLEAR = read clears
#define MPU_INT_CFG_DEFAULT     0x20U


bool MPU_Init(void);
bool MPU_ReadWhoAmI(uint8_t *whoami);
bool MPU_ReadAccel(int16_t *x, int16_t *y, int16_t *z);
bool MPU_ReadGyro(int16_t *x, int16_t *y, int16_t *z);
bool MPU_ReadTemp(int16_t *temp);

bool MPU_Sleep(void);
bool MPU_WakeUp(void);

bool IMU_writeReg(uint8_t reg, uint8_t data);

#endif
