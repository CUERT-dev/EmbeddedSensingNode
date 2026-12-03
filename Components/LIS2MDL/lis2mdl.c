#include "lis2mdl.h"
#include <limits.h>

#define LIS2MDL_HAL_ADDRESS (0x1EU << 1)
#define LIS2MDL_TIMEOUT_MS 100U

static int32_t read_register(void *handle, uint8_t reg, uint8_t *data, uint16_t length)
{
    LIS2MDL_Device *device = handle;
    if (length > 1U) {
        reg |= 0x80U;
    }
    return HAL_I2C_Mem_Read(device->i2c, LIS2MDL_HAL_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT, data,
                            length, LIS2MDL_TIMEOUT_MS) == HAL_OK
               ? 0
               : -1;
}

static int32_t write_register(void *handle, uint8_t reg, const uint8_t *data, uint16_t length)
{
    LIS2MDL_Device *device = handle;
    if (length > 1U) {
        reg |= 0x80U;
    }
    return HAL_I2C_Mem_Write(device->i2c, LIS2MDL_HAL_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT,
                             (uint8_t *)data, length, LIS2MDL_TIMEOUT_MS) == HAL_OK
               ? 0
               : -1;
}

HAL_StatusTypeDef LIS2MDL_Init(LIS2MDL_Device *device, I2C_HandleTypeDef *i2c)
{
    if (device == NULL) {
        return HAL_ERROR;
    }
    device->initialized = 0U;
    if (i2c == NULL) {
        return HAL_ERROR;
    }
    device->i2c = i2c;
    device->context = (stmdev_ctx_t){.read_reg = read_register,
                                     .write_reg = write_register,
                                     .mdelay = HAL_Delay,
                                     .handle = device};
    HAL_Delay(20U);
    uint8_t id = 0U;
    if (lis2mdl_device_id_get(&device->context, &id) != 0 || id != LIS2MDL_ID) {
        return HAL_ERROR;
    }
    if (lis2mdl_sw_reset(&device->context) != 0) {
        return HAL_ERROR;
    }

    if (lis2mdl_block_data_update_set(&device->context, PROPERTY_ENABLE) != 0 ||
        lis2mdl_power_mode_set(&device->context, LIS2MDL_HIGH_RESOLUTION) != 0 ||
        lis2mdl_offset_temp_comp_set(&device->context, PROPERTY_ENABLE) != 0 ||
        lis2mdl_set_rst_mode_set(&device->context, LIS2MDL_SENS_OFF_CANC_EVERY_ODR) != 0 ||
        lis2mdl_data_rate_set(&device->context, LIS2MDL_ODR_100Hz) != 0 ||
        lis2mdl_operating_mode_set(&device->context, LIS2MDL_CONTINUOUS_MODE) != 0) {
        return HAL_ERROR;
    }
    device->initialized = 1U;
    return HAL_OK;
}

HAL_StatusTypeDef LIS2MDL_Read(LIS2MDL_Device *device, LIS2MDL_Sample *sample)
{
    if (device == NULL || sample == NULL || device->initialized == 0U) {
        return HAL_ERROR;
    }
    uint8_t ready = 0U;
    if (lis2mdl_mag_data_ready_get(&device->context, &ready) != 0) {
        return HAL_ERROR;
    }
    if (ready == 0U) {
        return HAL_BUSY;
    }
    LIS2MDL_Sample next;
    if (lis2mdl_magnetic_raw_get(&device->context, next.raw) != 0) {
        return HAL_ERROR;
    }
    for (unsigned int axis = 0U; axis < 3U; ++axis) {
        next.nanotesla[axis] = (int32_t)next.raw[axis] * 150;
    }
    *sample = next;
    return HAL_OK;
}

HAL_StatusTypeDef LIS2MDL_CalculateFieldInfo(const LIS2MDL_Sample *sample, LIS2MDL_FieldInfo *info)
{
    if (sample == NULL || info == NULL) {
        return HAL_ERROR;
    }
    const float degrees_per_radian = 57.2957795131f;
    float x = (float)sample->nanotesla[0];
    float y = (float)sample->nanotesla[1];
    float z = (float)sample->nanotesla[2];
    float horizontal = sqrtf(x * x + y * y);
    float strength = sqrtf(x * x + y * y + z * z);
    *info = (LIS2MDL_FieldInfo){.strength_microtesla = strength / 1000.0f};
    if (horizontal > 0.0f) {
        info->heading_deg = atan2f(-y, x) * degrees_per_radian;
        if (info->heading_deg < 0.0f) {
            info->heading_deg += 360.0f;
        }
        if (info->heading_deg >= 360.0f) {
            info->heading_deg = 0.0f;
        }
        info->heading_valid = 1U;
    }
    if (strength > 0.0f) {
        info->inclination_deg = atan2f(z, horizontal) * degrees_per_radian;
        info->inclination_valid = 1U;
    }
    return HAL_OK;
}

HAL_StatusTypeDef LIS2MDL_ApplyCalibration(const LIS2MDL_Sample *sample,
                                           const LIS2MDL_Calibration *calibration,
                                           LIS2MDL_Sample *corrected)
{
    if (sample == NULL || calibration == NULL || corrected == NULL) {
        return HAL_ERROR;
    }
    LIS2MDL_Sample next = *sample;
    if (calibration->enabled != 0U) {
        for (unsigned int row = 0U; row < 3U; ++row) {
            float value = 0.0f;
            for (unsigned int column = 0U; column < 3U; ++column) {
                value += calibration->matrix[row][column] *
                         ((float)sample->nanotesla[column] - calibration->offset_nanotesla[column]);
            }
            if (!isfinite(value) || value < (float)INT32_MIN || value >= 2147483648.0f) {
                return HAL_ERROR;
            }
            next.nanotesla[row] = (int32_t)roundf(value);
        }
    }
    *corrected = next;
    return HAL_OK;
}
