#include "unity.h"
#include "imu_filter.h"



/**
 * @brief UT-003: Test moving average calculation on a sequence of BMI160 readings.
 * Verifies that all 6 axes (accel x/y/z, gyro x/y/z) are correctly averaged into out_filtered.
 */
void test_IMU_FilterData_NormalAveraging_CalculatesAccurateMeans(void) {
    BMI160_Data samples[3] = {
        { .accel_x = 0.90f, .accel_y = 0.10f, .accel_z = -0.20f, .gyro_x = 1.0f,  .gyro_y = -2.0f, .gyro_z = 0.5f },
        { .accel_x = 1.00f, .accel_y = 0.20f, .accel_z = -0.10f, .gyro_x = 2.0f,  .gyro_y = -1.0f, .gyro_z = 1.5f },
        { .accel_x = 1.10f, .accel_y = 0.00f, .accel_z =  0.00f, .gyro_x = 3.0f,  .gyro_y =  0.0f, .gyro_z = 1.0f }
    };
    BMI160_Data filtered = {0};

    IMU_FilterData(samples, 3, &filtered);

    /* Expected means:
       accel_x = (0.90 + 1.00 + 1.10) / 3 = 1.00
       accel_y = (0.10 + 0.20 + 0.00) / 3 = 0.10
       accel_z = (-0.20 + -0.10 + 0.00) / 3 = -0.10
       gyro_x  = (1.0 + 2.0 + 3.0) / 3 = 2.00
       gyro_y  = (-2.0 + -1.0 + 0.0) / 3 = -1.00
       gyro_z  = (0.5 + 1.5 + 1.0) / 3 = 1.00
    */
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.001f, 1.00f, filtered.accel_x, "accel_x mean mismatch");
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.001f, 0.10f, filtered.accel_y, "accel_y mean mismatch");
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.001f, -0.10f, filtered.accel_z, "accel_z mean mismatch");
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.001f, 2.00f, filtered.gyro_x, "gyro_x mean mismatch");
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.001f, -1.00f, filtered.gyro_y, "gyro_y mean mismatch");
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.001f, 1.00f, filtered.gyro_z, "gyro_z mean mismatch");
}

/**
 * @brief UT-004: Test edge cases: sample_count == 0 or NULL pointer.
 * Ensures the function handles zero count safely without division by zero.
 */
void test_IMU_FilterData_EmptyOrZeroSamples_HandlesGracefully(void) {
    BMI160_Data filtered = { .accel_x = 99.0f, .gyro_z = 99.0f };

    /* sample_count = 0 */
    IMU_FilterData(NULL, 0, &filtered);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, filtered.accel_x);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, filtered.gyro_z);

    /* Negative count */
    filtered.accel_x = 99.0f;
    IMU_FilterData(NULL, -5, &filtered);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, filtered.accel_x);
}

/**
 * @brief Test single sample pass-through.
 */
void test_IMU_FilterData_SingleSample_PassesThrough(void) {
    BMI160_Data single_sample = {
        .accel_x = 0.5f, .accel_y = -0.5f, .accel_z = 0.98f,
        .gyro_x = 10.0f, .gyro_y = -10.0f, .gyro_z = 0.0f
    };
    BMI160_Data filtered = {0};

    IMU_FilterData(&single_sample, 1, &filtered);

    TEST_ASSERT_EQUAL_FLOAT(0.5f, filtered.accel_x);
    TEST_ASSERT_EQUAL_FLOAT(-0.5f, filtered.accel_y);
    TEST_ASSERT_EQUAL_FLOAT(0.98f, filtered.accel_z);
    TEST_ASSERT_EQUAL_FLOAT(10.0f, filtered.gyro_x);
    TEST_ASSERT_EQUAL_FLOAT(-10.0f, filtered.gyro_y);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, filtered.gyro_z);
}
