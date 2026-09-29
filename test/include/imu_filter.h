#ifndef IMU_FILTER_H
#define IMU_FILTER_H

#include "bmi160.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Smooths noisy BMI160 readings by calculating a moving average over raw samples.
 * @param raw_samples Array of BMI160_Data readings.
 * @param sample_count Number of readings in raw_samples.
 * @param out_filtered Pointer to BMI160_Data struct to receive averaged result.
 */
void IMU_FilterData(BMI160_Data *raw_samples, int sample_count, BMI160_Data *out_filtered);

#ifdef __cplusplus
}
#endif

#endif /* IMU_FILTER_H */
