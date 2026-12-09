#include "lis2mdl.h"
#include "magnetometer_monitor.h"
#include "sensor_state.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t registers[256];
static uint32_t tick;
static uint16_t fail_register = 256U;
static uint8_t stuck_reset;
static I2C_HandleTypeDef bus;
static UART_HandleTypeDef uart;
static char output[4096];
static Compass_State compass_state;

SensorStamp SensorState_Stamp(uint8_t valid)
{
    return (SensorStamp){.timestamp_ms = tick, .valid = valid};
}

void SensorState_WriteCompass(Compass_State value)
{
    value.stamp.sequence = compass_state.stamp.sequence + 1U;
    compass_state = value;
}

uint32_t HAL_GetTick(void)
{
    return tick;
}

void HAL_Delay(uint32_t delay)
{
    tick += delay;
}

HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *handle, uint16_t address, uint16_t reg,
                                   uint16_t size, uint8_t *data, uint16_t length, uint32_t timeout)
{
    assert(handle == &bus && address == 0x3CU && size == I2C_MEMADD_SIZE_8BIT);
    assert(length == 1U || (reg & 0x80U) != 0U);
    reg &= 0x7FU;
    assert(timeout == 100U && reg + length <= sizeof(registers));
    if (reg == fail_register) {
        return HAL_ERROR;
    }
    memcpy(data, registers + reg, length);
    return HAL_OK;
}

HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *handle, uint16_t address, uint16_t reg,
                                    uint16_t size, uint8_t *data, uint16_t length, uint32_t timeout)
{
    assert(handle == &bus && address == 0x3CU && size == I2C_MEMADD_SIZE_8BIT);
    assert(length == 1U || (reg & 0x80U) != 0U);
    reg &= 0x7FU;
    assert(timeout == 100U && reg + length <= sizeof(registers));
    if (reg == fail_register) {
        return HAL_ERROR;
    }
    memcpy(registers + reg, data, length);
    if (reg == LIS2MDL_CFG_REG_A && (data[0] & 0x20U) != 0U && stuck_reset == 0U) {
        memset(registers + LIS2MDL_CFG_REG_A, 0, 3U);
        registers[LIS2MDL_CFG_REG_A] = 3U;
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *handle, const uint8_t *data,
                                    uint16_t length, uint32_t timeout)
{
    assert(handle == &uart && timeout == 100U);
    size_t used = strlen(output);
    assert(used + length < sizeof(output));
    memcpy(output + used, data, length);
    output[used + length] = '\0';
    return HAL_OK;
}

static void reset_fixture(void)
{
    memset(registers, 0, sizeof(registers));
    registers[LIS2MDL_WHO_AM_I] = LIS2MDL_ID;
    tick = 0U;
    compass_state = (Compass_State){0};
    fail_register = 256U;
    stuck_reset = 0U;
    output[0] = '\0';
}

static void check_field(int32_t x, int32_t y, int32_t z, float heading, float inclination,
                        float strength, uint8_t heading_valid, uint8_t inclination_valid)
{
    LIS2MDL_Sample sample = {.nanotesla = {x, y, z}};
    LIS2MDL_FieldInfo info;
    assert(LIS2MDL_CalculateFieldInfo(&sample, &info) == HAL_OK);
    assert(info.heading_valid == heading_valid && info.inclination_valid == inclination_valid);
    if (heading_valid != 0U) {
        assert(fabsf(info.heading_deg - heading) < 0.02f);
        assert(info.heading_deg >= 0.0f && info.heading_deg < 360.0f);
    }
    if (inclination_valid != 0U) {
        assert(fabsf(info.inclination_deg - inclination) < 0.02f);
    }
    assert(fabsf(info.strength_microtesla - strength) < 0.02f);
}

int main(void)
{
    LIS2MDL_Calibration correction = {
        .offset_nanotesla = {100.0f, -200.0f, 50.0f},
        .matrix = {{2.0f, 0.5f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 0.5f}},
        .enabled = 1U};
    LIS2MDL_Sample calibration_input = {.raw = {1, 2, 3}, .nanotesla = {110, -180, 80}};
    LIS2MDL_Sample calibration_output;
    assert(LIS2MDL_ApplyCalibration(&calibration_input, &correction, &calibration_output) ==
           HAL_OK);
    assert(calibration_output.nanotesla[0] == 30 && calibration_output.nanotesla[1] == 20 &&
           calibration_output.nanotesla[2] == 15 && calibration_output.raw[1] == 2);
    correction.enabled = 0U;
    assert(LIS2MDL_ApplyCalibration(&calibration_input, &correction, &calibration_output) ==
           HAL_OK);
    assert(calibration_output.nanotesla[0] == 110);
    correction.enabled = 1U;
    correction.matrix[0][0] = NAN;
    assert(LIS2MDL_ApplyCalibration(&calibration_input, &correction, &calibration_output) ==
           HAL_ERROR);
    assert(calibration_output.nanotesla[0] == 110);
    assert(LIS2MDL_ApplyCalibration(NULL, &correction, &calibration_output) == HAL_ERROR);
    check_field(1000, 0, 0, 0.0f, 0.0f, 1.0f, 1U, 1U);
    check_field(0, -1000, 0, 90.0f, 0.0f, 1.0f, 1U, 1U);
    check_field(-1000, 0, 0, 180.0f, 0.0f, 1.0f, 1U, 1U);
    check_field(0, 1000, 0, 270.0f, 0.0f, 1.0f, 1U, 1U);
    check_field(3000, -4000, 12000, 53.1301f, 67.3801f, 13.0f, 1U, 1U);
    check_field(0, 0, 1000, 0.0f, 90.0f, 1.0f, 0U, 1U);
    check_field(0, 0, -1000, 0.0f, -90.0f, 1.0f, 0U, 1U);
    check_field(0, 0, 0, 0.0f, 0.0f, 0.0f, 0U, 0U);
    check_field(500000, 0, -1000, 0.0f, -0.1146f, 500.001f, 1U, 1U);
    check_field(1000000, 1, 0, 359.9999f, 0.0f, 1000.0f, 1U, 1U);
    LIS2MDL_FieldInfo info;
    LIS2MDL_Sample empty_sample = {0};
    assert(LIS2MDL_CalculateFieldInfo(NULL, &info) == HAL_ERROR);
    assert(LIS2MDL_CalculateFieldInfo(&empty_sample, NULL) == HAL_ERROR);
    LIS2MDL_Device device = {0};
    LIS2MDL_Sample sample = {.raw = {123, 456, 789}, .nanotesla = {1, 2, 3}};
    reset_fixture();
    assert(LIS2MDL_Read(&device, &sample) == HAL_ERROR);
    assert(LIS2MDL_Init(NULL, &bus) == HAL_ERROR);
    assert(LIS2MDL_Init(&device, NULL) == HAL_ERROR);
    registers[LIS2MDL_WHO_AM_I] = 0U;
    assert(LIS2MDL_Init(&device, &bus) == HAL_ERROR);
    reset_fixture();
    stuck_reset = 1U;
    assert(LIS2MDL_Init(&device, &bus) == HAL_ERROR);
    assert(tick < 200U && device.initialized == 0U);
    reset_fixture();
    fail_register = LIS2MDL_CFG_REG_C;
    assert(LIS2MDL_Init(&device, &bus) == HAL_ERROR);
    assert(device.initialized == 0U);
    reset_fixture();
    assert(LIS2MDL_Init(&device, &bus) == HAL_OK);
    assert(registers[LIS2MDL_CFG_REG_A] == 0x8CU);
    assert(registers[LIS2MDL_CFG_REG_B] == 0x02U);
    assert(registers[LIS2MDL_CFG_REG_C] == 0x10U);
    assert(LIS2MDL_Read(&device, &sample) == HAL_BUSY);
    assert(sample.raw[0] == 123 && sample.nanotesla[0] == 1);
    registers[LIS2MDL_STATUS_REG] = 8U;
    const uint8_t raw[] = {0xFF, 0x7F, 0x00, 0x80, 0xFF, 0xFF};
    memcpy(registers + LIS2MDL_OUTX_L_REG, raw, sizeof(raw));
    assert(LIS2MDL_Read(&device, &sample) == HAL_OK);
    assert(sample.raw[0] == 32767 && sample.raw[1] == -32768 && sample.raw[2] == -1);
    assert(sample.nanotesla[0] == 4915050 && sample.nanotesla[1] == -4915200);
    assert(sample.nanotesla[2] == -150);
    fail_register = LIS2MDL_OUTX_L_REG;
    assert(LIS2MDL_Read(&device, &sample) == HAL_ERROR);
    assert(sample.raw[0] == 32767);
    fail_register = LIS2MDL_STATUS_REG;
    assert(LIS2MDL_Read(&device, &sample) == HAL_ERROR);
    fail_register = LIS2MDL_WHO_AM_I;
    assert(LIS2MDL_Init(&device, &bus) == HAL_ERROR);
    assert(LIS2MDL_Read(&device, &sample) == HAL_ERROR);

    reset_fixture();
    MagnetometerMonitor_Init(&bus, &uart);
    assert(strstr(output, "LIS2MDL ready") != NULL);
    registers[LIS2MDL_STATUS_REG] = 8U;
    memcpy(registers + LIS2MDL_OUTX_L_REG, raw, sizeof(raw));
    MagnetometerMonitor_Process();
    assert(strstr(output, "X=4915050 Y=-4915200 Z=-150 nT") != NULL);
    assert(compass_state.stamp.valid == 1U && compass_state.stamp.sequence == 1U);
    const uint8_t angle_raw[] = {0x18, 0xFC, 0xE8, 0x03, 0x18, 0xFC};
    memcpy(registers + LIS2MDL_OUTX_L_REG, angle_raw, sizeof(angle_raw));
    size_t output_before = strlen(output);
    MagnetometerMonitor_Process();
    assert(strlen(output) == output_before);
    tick += 50U;
    MagnetometerMonitor_Process();
    assert(strstr(output, "YawMag=") != NULL && strstr(output, "FieldTilt=") != NULL);
    assert(strstr(output, "FieldStrength=") != NULL && strstr(output, "Cal=") != NULL);
    memset(registers + LIS2MDL_OUTX_L_REG, 0, sizeof(angle_raw));
    tick += 50U;
    MagnetometerMonitor_Process();
    registers[LIS2MDL_STATUS_REG] = 0U;
    tick += 1000U;
    MagnetometerMonitor_Process();
    assert(strstr(output, "data timeout") != NULL);
    assert(compass_state.stamp.valid == 0U);
    tick += 1000U;
    MagnetometerMonitor_Process();
    assert(strstr(output, "retrying\r\nLIS2MDL ready") != NULL);
    reset_fixture();
    fail_register = LIS2MDL_WHO_AM_I;
    MagnetometerMonitor_Init(&bus, &uart);
    assert(strstr(output, "init failed") != NULL);
    fail_register = 256U;
    tick += 1000U;
    MagnetometerMonitor_Process();
    assert(strstr(output, "LIS2MDL ready") != NULL);
    puts("LIS2MDL tests passed: configuration, signed samples, failures, timeout, serial, "
         "recovery, angles");
    return 0;
}
