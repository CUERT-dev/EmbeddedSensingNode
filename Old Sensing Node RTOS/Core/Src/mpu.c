/**
 * @file mpu6500.c
 * @brief MPU6500 accelerometer and gyroscope driver
 * @details This file contains the implementation of the
 *          MPU6500 accelerometer and gyroscope driver, supporting various
 *          operations.
 * @author Cengiz Sinan Kostakoglu
 * @version 1.0
 * @date 2025-06-08
 */

#include <mpu.h>
#include "UART_PRINT.h"
#include <stdio.h>

#ifndef MPU6500_I2C_HANDLE
extern I2C_HandleTypeDef hi2c1;
#define MPU_I2C_HANDLE hi2c1
#endif


/* MPU6500 I2C Address */
bool IMU_writeReg(uint8_t reg, uint8_t data)
{
    for (uint32_t i = 0; i < I2C_RETRY_COUNT; i++) {
        if (HAL_I2C_Mem_Write(&MPU_I2C_HANDLE,
                              MPU_I2C_ADDR,
                              reg,
                              I2C_MEMADD_SIZE_8BIT,
                              &data,
                              1,
                              MPU_I2C_TIMEOUT_MS) == HAL_OK) {
            return true;
        }
        //HAL_Delay(1U);
    }
    return false;
}

static bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    for (uint32_t i = 0; i < I2C_RETRY_COUNT; i++) {
        if (HAL_I2C_Mem_Read(&MPU_I2C_HANDLE,
                             MPU_I2C_ADDR,
                             reg,
                             I2C_MEMADD_SIZE_8BIT,
                             buf,
                             len,
                             MPU_I2C_TIMEOUT_MS) == HAL_OK) {
            return true;
        }
        //HAL_Delay(1U);
    }
    return false;
}

bool MPU_Init(void)
{
	#if MPU_DEBUG == 1
		uart_printf("MPU: Init\r\n");
	#endif
	uint8_t whoami;

	// 1. Check WHO_AM_I

	if (!MPU_ReadWhoAmI(&whoami)) {
		#if MPU_DEBUG == 1
			uart_printf("Couldn't Read WHOAMI\n");
		#endif
		return false;
	}


	// MPU6050 should return 0x68
	#if MPU_DEBUG == 1
		uart_printf("WHOAMI = 0x%02X Default = 0x%02X or 0x%02X or 0x%02X\r\n", whoami,WHO_AM_I1 ,WHO_AM_I2 ,WHO_AM_I3);

	#endif

	if (whoami != WHO_AM_I1 && whoami != WHO_AM_I2 && whoami != WHO_AM_I3) {
		// MPU6050 should return 0x68
		#if MPU_DEBUG == 1
			uart_printf("WHOAMI Not Default\r\n");
		#endif
		return false;
	}

	#if  MPUTYPE == MPU6500
		/* 1. Reset device */
		if (!IMU_writeReg(PWR_MGMT_1, MPU_RESET_DEVICE)){
			#if MPU_DEBUG == 1
				uart_printf("Couldn't write PWR_MGMT_1 \r\n");
			#endif
			return false;
		}

		HAL_Delay(50U);

		/* 2. Wake up & select PLL clock */
		if (!IMU_writeReg(PWR_MGMT_1, MPU_CLK_PLL_XGYRO))
		{
			#if MPU_DEBUG == 1
				uart_printf("Couldn't write PWR_MGMT_1 \r\n");
			#endif
			return false;
		}

		/* 3. Accelerometer: ±2g, low noise */
		if (!IMU_writeReg(ACCEL_CONFIG, MPU_ACCEL_FS_2G))
		{
			#if MPU_DEBUG == 1
				uart_printf("Couldn't write ACCEL_CONFIG \r\n");
			#endif
			return false;
		}

    	if (!IMU_writeReg(ACCEL_CONFIG_2, MPU_ACCEL_DLPF_5HZ))
    	{
    		#if MPU_DEBUG == 1
    			uart_printf("Couldn't write ACCEL_CONFIG_2 \r\n");
    		#endif
    		return false;
    	}

    	/* 4. Gyroscope: ±500 dps, low pass */
    	if (!IMU_writeReg(GYRO_CONFIG, MPU_GYRO_FS_500DPS))
    	{
    		#if MPU_DEBUG == 1
    	    	uart_printf("Couldn't write GYRO_CONFIG \r\n");
    	    #endif
    	    return false;
    	}

    	if (!IMU_writeReg(CONFIG, MPU_GYRO_DLPF_5HZ))
    	{
        	#if MPU_DEBUG == 1
        	    uart_printf("Couldn't write CONFIG \r\n");
        	#endif
        	return false;
    	}

    	/* 5. Interrupt pin configuration */
    	if (!IMU_writeReg(INT_PIN_CFG, MPU_INT_CFG_DEFAULT))
    	{
    		#if MPU_DEBUG == 1
    			uart_printf("Couldn't write INT_PIN_CFG \r\n");
    	    #endif
    	    return false;
    	}

	#elif MPUTYPE == MPU6050
    	/* 1. Reset device */
    	if (!IMU_writeReg(PWR_MGMT_1, MPU_RESET_DEVICE))
    	{
    		#if MPU_DEBUG == 1
    			uart_printf("Couldn't write PWR_MGMT_1 \r\n");
    		#endif
    		return false;
    	}

    	HAL_Delay(50U);

  		/* 2. Wake up & select PLL clock */
  		if (!IMU_writeReg(PWR_MGMT_1, MPU_CLK_PLL_XGYRO))
  		{
  			#if MPU_DEBUG == 1
  				uart_printf("Couldn't write PWR_MGMT_1 \r\n");
  		    #endif
  		    return false;
  		}

  		/* 3. Accelerometer: ±2g, low noise */
    	if (!IMU_writeReg(ACCEL_CONFIG, MPU_ACCEL_FS_2G))
    	{
    		#if MPU_DEBUG == 1
    			uart_printf("Couldn't write ACCEL_CONFIG \r\n");
    		#endif
    		return false;
    	}

    	/* 4. Gyroscope: ±500 dps, low pass */
    	if (!IMU_writeReg(GYRO_CONFIG, MPU_GYRO_FS_500DPS))
    	{
    		#if MPU_DEBUG == 1
    			uart_printf("Couldn't write GYRO_CONFIG \r\n");
    	    #endif
    	    return false;
    	}

    	if (!IMU_writeReg(CONFIG, MPU_GYRO_DLPF_5HZ))
    	{
    		#if MPU_DEBUG == 1
    	    	uart_printf("Couldn't write CONFIG \r\n");
    	    #endif
    	    return false;
    	}
    #endif




#if MPU_DEBUG == 1
    uart_printf("MPU Init OK\r\n");
#endif

    return true;
}


bool MPU_ReadWhoAmI(uint8_t *id) {
  if (!id) return false;
  return readRegs(WHO_AM_I1, id, 1);
}

bool MPU_ReadAccel(int16_t *x, int16_t *y, int16_t *z) {
  uint8_t buf[6];
  if (!readRegs(ACCEL_XOUT_H, buf, 6)) return false;
  *x = (buf[0] << 8) | buf[1];
  *y = (buf[2] << 8) | buf[3];
  *z = (buf[4] << 8) | buf[5];
  return true;
}

bool MPU_ReadGyro(int16_t *x, int16_t *y, int16_t *z) {
  uint8_t buf[6];
  if (!readRegs(GYRO_XOUT_H, buf, 6)) return false;
  *x = (buf[0] << 8) | buf[1];
  *y = (buf[2] << 8) | buf[3];
  *z = (buf[4] << 8) | buf[5];
  return true;
}

bool MPU_ReadTemp(int16_t *t) {
  uint8_t buf[2];
  if (!readRegs(TEMP_OUT_H, buf, 2)) return false;
  *t = (buf[0] << 8) | buf[1];
  return true;
}

bool MPU_Sleep(void) {
  return IMU_writeReg(PWR_MGMT_1, MPU_SLEEP_ENABLE);
}

bool MPU_WakeUp(void) {
  return IMU_writeReg(PWR_MGMT_1, MPU_CLK_PLL_XGYRO);
}
