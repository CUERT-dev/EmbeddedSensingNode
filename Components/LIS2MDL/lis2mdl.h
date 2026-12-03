#ifndef LIS2MDL_H
#define LIS2MDL_H

#include "lis2mdl_reg.h"
#include "stm32g4xx_hal.h"

typedef struct {
    stmdev_ctx_t context;
    I2C_HandleTypeDef *i2c;
    uint8_t initialized;
} LIS2MDL_Device;

typedef struct {
    int16_t raw[3];
    int32_t nanotesla[3];
} LIS2MDL_Sample;

typedef struct {
    float heading_deg;
    float inclination_deg;
    float strength_microtesla;
    uint8_t heading_valid;
    uint8_t inclination_valid;
} LIS2MDL_FieldInfo;

typedef struct {
    float offset_nanotesla[3];
    float matrix[3][3];
    uint8_t enabled;
} LIS2MDL_Calibration;

HAL_StatusTypeDef LIS2MDL_Init(LIS2MDL_Device *device, I2C_HandleTypeDef *i2c);
HAL_StatusTypeDef LIS2MDL_Read(LIS2MDL_Device *device, LIS2MDL_Sample *sample);
HAL_StatusTypeDef LIS2MDL_CalculateFieldInfo(const LIS2MDL_Sample *sample, LIS2MDL_FieldInfo *info);
HAL_StatusTypeDef LIS2MDL_ApplyCalibration(const LIS2MDL_Sample *sample,
                                           const LIS2MDL_Calibration *calibration,
                                           LIS2MDL_Sample *corrected);

#endif
