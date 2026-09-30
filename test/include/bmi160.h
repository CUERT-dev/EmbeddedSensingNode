#ifndef BMI160_H
#define BMI160_H

#include <stdint.h>
#include <stdbool.h>
#include "mock_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float accel_x, accel_y, accel_z; // in g
    float gyro_x, gyro_y, gyro_z;    // in degrees per second
} BMI160_Data;

#define BMI160_WHO_AM_I_REG   0x00
#define BMI160_CHIP_ID        0xD8

/**
 * @brief Reads acceleration and gyroscope data from BMI160 over I2C.
 * @param hi2c Pointer to I2C handle.
 * @param out_data Pointer to BMI160_Data struct to receive sensor values.
 * @return HAL_OK on success, HAL_ERROR on sensor unresponsiveness or error.
 */
HAL_StatusTypeDef BMI160_ReadData(I2C_HandleTypeDef *hi2c, BMI160_Data *out_data);

#ifdef __cplusplus
}
#endif

#endif /* BMI160_H */
