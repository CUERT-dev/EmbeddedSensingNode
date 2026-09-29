#include "unity.h"
#include "bmi160.h"

/* Declarations for mock control functions in mock_implementations.c */
void Mock_BMI160_SetChipId(uint8_t chip_id);
void Mock_BMI160_SetBusStatus(bool bus_ok);
void Mock_BMI160_SetSensorState(const BMI160_Data *data);

static I2C_HandleTypeDef mock_i2c;



/**
 * @brief UT-005: Test BMI160 read when sensor WHO_AM_I matches expected 0xD8.
 * Verifies HAL_OK is returned and struct is populated with physical readings.
 */
void test_BMI160_ReadData_ValidChipId_ReturnsOkAndPopulatesStruct(void) {
    Mock_BMI160_SetChipId(BMI160_CHIP_ID);
    Mock_BMI160_SetBusStatus(true);
    BMI160_Data expected = {
        .accel_x = 0.02f, .accel_y = -0.01f, .accel_z = 0.99f,
        .gyro_x = 0.5f,   .gyro_y = -0.2f,   .gyro_z = 0.0f
    };
    Mock_BMI160_SetSensorState(&expected);

    BMI160_Data actual = {0};
    HAL_StatusTypeDef status = BMI160_ReadData(&mock_i2c, &actual);

    TEST_ASSERT_EQUAL_INT_MESSAGE(HAL_OK, status, "BMI160_ReadData should return HAL_OK when sensor is healthy");
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, expected.accel_x, actual.accel_x);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, expected.accel_y, actual.accel_y);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, expected.accel_z, actual.accel_z);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, expected.gyro_x, actual.gyro_x);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, expected.gyro_y, actual.gyro_y);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, expected.gyro_z, actual.gyro_z);
}

/**
 * @brief Test BMI160 failure when WHO_AM_I returns unexpected chip ID.
 */
void test_BMI160_ReadData_InvalidChipId_ReturnsError(void) {
    Mock_BMI160_SetChipId(0x00); /* Wrong ID */

    BMI160_Data actual = {0};
    HAL_StatusTypeDef status = BMI160_ReadData(&mock_i2c, &actual);

    TEST_ASSERT_EQUAL_INT_MESSAGE(HAL_ERROR, status, "BMI160_ReadData should return HAL_ERROR on wrong chip ID");
}

/**
 * @brief Test BMI160 failure on I2C bus error.
 */
void test_BMI160_ReadData_BusFailure_ReturnsError(void) {
    Mock_BMI160_SetBusStatus(false);

    BMI160_Data actual = {0};
    HAL_StatusTypeDef status = BMI160_ReadData(&mock_i2c, &actual);

    TEST_ASSERT_EQUAL_INT_MESSAGE(HAL_ERROR, status, "BMI160_ReadData should return HAL_ERROR on I2C bus error");
}

/**
 * @brief Test NULL pointer protection.
 */
void test_BMI160_ReadData_NullPointer_ReturnsError(void) {
    HAL_StatusTypeDef status = BMI160_ReadData(&mock_i2c, NULL);
    TEST_ASSERT_EQUAL_INT(HAL_ERROR, status);
}
