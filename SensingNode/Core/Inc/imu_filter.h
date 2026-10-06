#ifndef IMU_FILTER_H
#define IMU_FILTER_H

#include <stdint.h>
#include <stdbool.h>

// IMU sensor data structure definition (reused from Boody's driver)
typedef struct {
    float accel_x, accel_y, accel_z; // in g
    float gyro_x, gyro_y, gyro_z;    // in degrees per second
} BMI160_Data;

/**
 * @brief Computes the arithmetic mean of raw IMU samples to smooth out noise.
 * @param raw_samples Pointer to an array containing raw IMU sensor readings.
 * @param sample_count Number of samples inside the raw_samples array.
 * @param out_filtered Pointer to the destination structure where averaged values are written by reference.
 */
void IMU_FilterData(BMI160_Data *raw_samples, int sample_count, BMI160_Data *out_filtered);

#endif // IMU_FILTER_H