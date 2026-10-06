/**
 * @file    bmi160.c
 * @brief   BMI160 IMU driver (I2C) for STM32F1, HAL based.
 *
 * Register addresses and commands come from Bosch's bmi160_defs.h.
 * Conversion factors (LSB per g / per dps) come from the BMI160 datasheet.
 */
#include "bmi160.h"

#include <stdbool.h>
#include <stdint.h>

/* ---- Register map ---- */
#define BMI160_REG_CHIP_ID      0x00U   /* WHO_AM_I register */
#define BMI160_REG_DATA_START   0x0CU   /* GYR_X_L; 12 bytes: gyro XYZ then accel XYZ */
#define BMI160_REG_ACC_RANGE    0x41U   /* accelerometer range select */
#define BMI160_REG_GYR_RANGE    0x43U   /* gyroscope range select */
#define BMI160_REG_CMD          0x7EU   /* command register (power modes, reset) */

/* ---- Values written to or expected from the registers above ---- */
#define BMI160_CHIP_ID_VALUE    0xD1U   /* expected WHO_AM_I answer */
#define BMI160_CMD_ACC_NORMAL   0x11U   /* put accelerometer in normal mode */
#define BMI160_CMD_GYR_NORMAL   0x15U   /* put gyroscope in normal mode */
#define BMI160_ACC_RANGE_2G     0x03U   /* accelerometer range +/-2 g */
#define BMI160_GYR_RANGE_2000   0x00U   /* gyroscope range +/-2000 deg/s */

/* ---- Raw-to-physical conversion (valid for the ranges selected above) ---- */
#define BMI160_ACC_LSB_PER_G    16384.0f  /* +/-2 g     */
#define BMI160_GYR_LSB_PER_DPS  16.4f     /* +/-2000 dps */

/* ---- Timing and sizes ---- */
#define BMI160_ACC_STARTUP_MS   5U        /* datasheet: 3.8 ms  */
#define BMI160_GYR_STARTUP_MS   85U       /* datasheet: 80 ms   */
#define BMI160_I2C_TIMEOUT_MS   100U      /* max wait for one I2C transfer */
#define BMI160_DATA_LEN         12U       /* 6 bytes gyro + 6 bytes accel */

/* HAL wants the 8 bit (shifted) address */
#define BMI160_ADDR_8BIT        ((uint16_t)(BMI160_I2C_ADDR << 1))

/* Read len bytes starting at register reg into buf. */
static HAL_StatusTypeDef bmi160_read_regs(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t *buf, uint16_t len)
{
    return HAL_I2C_Mem_Read(hi2c, BMI160_ADDR_8BIT, reg, I2C_MEMADD_SIZE_8BIT, buf, len, BMI160_I2C_TIMEOUT_MS);
}

/* Write one byte to register reg. */
static HAL_StatusTypeDef bmi160_write_reg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(hi2c, BMI160_ADDR_8BIT, reg, I2C_MEMADD_SIZE_8BIT, &value, 1U, BMI160_I2C_TIMEOUT_MS);
}

/* Join two bytes (low byte first) into one signed 16 bit value. */
static int16_t bmi160_to_i16(uint8_t lo, uint8_t hi)
{
    return (int16_t)(((uint16_t)hi << 8) | lo);
}

/* true once the sensor has been checked and powered up */
static bool initialized;

HAL_StatusTypeDef BMI160_ReadData(I2C_HandleTypeDef *hi2c, BMI160_Data *out_data)
{
    uint8_t raw[BMI160_DATA_LEN] = {0};

    /* Reject bad arguments before touching the bus */
    if (hi2c == NULL || out_data == NULL) return HAL_ERROR;

    /* One-time setup: runs on the first call, and again after a failed read */
    if (!initialized)
    {
        /* 1. WHO_AM_I: make sure we are talking to a BMI160 */
        uint8_t id = 0;
        if (bmi160_read_regs(hi2c, BMI160_REG_CHIP_ID, &id, 1U) != HAL_OK) return HAL_ERROR;
        if (id != BMI160_CHIP_ID_VALUE)                                    return HAL_ERROR;

        /* 2. Wake up: the sensor starts in suspend and outputs nothing */
        if (bmi160_write_reg(hi2c, BMI160_REG_CMD, BMI160_CMD_ACC_NORMAL) != HAL_OK) return HAL_ERROR;
        HAL_Delay(BMI160_ACC_STARTUP_MS);
        if (bmi160_write_reg(hi2c, BMI160_REG_CMD, BMI160_CMD_GYR_NORMAL) != HAL_OK) return HAL_ERROR;
        HAL_Delay(BMI160_GYR_STARTUP_MS);

        /* 3. Set the ranges the conversion factors above assume */
        if (bmi160_write_reg(hi2c, BMI160_REG_ACC_RANGE, BMI160_ACC_RANGE_2G)   != HAL_OK) return HAL_ERROR;
        if (bmi160_write_reg(hi2c, BMI160_REG_GYR_RANGE, BMI160_GYR_RANGE_2000) != HAL_OK) return HAL_ERROR;

        initialized = true;
    }

    /* Burst read: gyro XYZ and accel XYZ are back to back, so one read gets all 12 bytes */
    if (bmi160_read_regs(hi2c, BMI160_REG_DATA_START, raw, BMI160_DATA_LEN) != HAL_OK)
    {
        initialized = false;   /* re-check WHO_AM_I and re-init on the next call */
        return HAL_ERROR;
    }

    /* raw[0..5] = gyro X,Y,Z   raw[6..11] = accel X,Y,Z   (low byte first).
     * Only written after the read succeeded, so a failure leaves out_data untouched. */
    out_data->gyro_x  = (float)bmi160_to_i16(raw[0],  raw[1])  / BMI160_GYR_LSB_PER_DPS;
    out_data->gyro_y  = (float)bmi160_to_i16(raw[2],  raw[3])  / BMI160_GYR_LSB_PER_DPS;
    out_data->gyro_z  = (float)bmi160_to_i16(raw[4],  raw[5])  / BMI160_GYR_LSB_PER_DPS;
    out_data->accel_x = (float)bmi160_to_i16(raw[6],  raw[7])  / BMI160_ACC_LSB_PER_G;
    out_data->accel_y = (float)bmi160_to_i16(raw[8],  raw[9])  / BMI160_ACC_LSB_PER_G;
    out_data->accel_z = (float)bmi160_to_i16(raw[10], raw[11]) / BMI160_ACC_LSB_PER_G;

    return HAL_OK;
}