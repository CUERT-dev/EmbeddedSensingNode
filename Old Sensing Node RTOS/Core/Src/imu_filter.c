#include "imu_filter.h"
#include <stddef.h>

void IMU_FilterData(BMI160_Data *raw_samples, int sample_count, BMI160_Data *out_filtered) {
    // Check for NULL pointers and valid sample count
    if (raw_samples == NULL || out_filtered == NULL || sample_count <= 0) {
        return;
    }

    float sum_ax = 0.0f, sum_ay = 0.0f, sum_az = 0.0f;
    float sum_gx = 0.0f, sum_gy = 0.0f, sum_gz = 0.0f;

    // Accumulate sensor values across all samples
    for (int i = 0; i < sample_count; i++) {
        sum_ax += raw_samples[i].accel_x;
        sum_ay += raw_samples[i].accel_y;
        sum_az += raw_samples[i].accel_z;

        sum_gx += raw_samples[i].gyro_x;
        sum_gy += raw_samples[i].gyro_y;
        sum_gz += raw_samples[i].gyro_z;
    }

    // Compute average and write to destination struct by reference
    out_filtered->accel_x = sum_ax / sample_count;
    out_filtered->accel_y = sum_ay / sample_count;
    out_filtered->accel_z = sum_az / sample_count;

    out_filtered->gyro_x = sum_gx / sample_count;
    out_filtered->gyro_y = sum_gy / sample_count;
    out_filtered->gyro_z = sum_gz / sample_count;
}