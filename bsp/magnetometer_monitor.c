#include "magnetometer_monitor.h"
#include "lis2mdl.h"
#include "lis2mdl_calibration.h"
#include "sensor_state.h"
#include <stdio.h>
#include <string.h>

static LIS2MDL_Device magnetometer;
static I2C_HandleTypeDef *sensor_bus;
static UART_HandleTypeDef *serial_port;
static uint32_t last_attempt;
static uint32_t last_sample;
static uint8_t connected;
static uint32_t last_print;
static const LIS2MDL_Calibration calibration = {.offset_nanotesla = LIS2MDL_CALIBRATION_OFFSET_NT,
                                                .matrix = LIS2MDL_CALIBRATION_MATRIX,
                                                .enabled = LIS2MDL_CALIBRATION_STATE != 0U};

static void print_trace(const char *text)
{
#if defined(__CORTEX_M) && (__CORTEX_M == 4U)
    if ((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) == 0U ||
        (ITM->TCR & ITM_TCR_ITMENA_Msk) == 0U || (ITM->TER & 1U) == 0U) {
        return;
    }
    while (*text != '\0') {
        uint32_t remaining = 10000U;
        while (ITM->PORT[0].u32 == 0U) {
            if (--remaining == 0U) {
                return;
            }
        }
        ITM->PORT[0].u8 = (uint8_t)*text++;
    }
#else
    (void)text;
#endif
}

static void print_text(const char *text)
{
    if (serial_port == NULL)
        return;
    print_trace(text);
    if (serial_port != NULL) {
        (void)HAL_UART_Transmit(serial_port, (const uint8_t *)text, (uint16_t)strlen(text), 100U);
    }
}

static void connect_sensor(void)
{
    connected = LIS2MDL_Init(&magnetometer, sensor_bus) == HAL_OK;
    last_attempt = HAL_GetTick();
    last_sample = last_attempt;
    last_print = last_attempt - 50U;
    print_text(connected ? "LIS2MDL ready: sensor=100Hz display=20Hz; raw XYZ=nT\r\n"
                         : "LIS2MDL init failed: check 3V3, CS high, SDA/SCL and pull-ups\r\n");
    if (connected != 0U) {
        print_text("YawMag=level magnetic heading; FieldTilt=field angle, NOT pitch/roll\r\n");
    }
}

void MagnetometerMonitor_Init(I2C_HandleTypeDef *i2c, UART_HandleTypeDef *uart)
{
    sensor_bus = i2c;
    serial_port = uart;
    connect_sensor();
}

void MagnetometerMonitor_Process(void)
{
    if (connected == 0U) {
        if (HAL_GetTick() - last_attempt >= 1000U) {
            connect_sensor();
        }
        return;
    }
    LIS2MDL_Sample sample;
    HAL_StatusTypeDef status = LIS2MDL_Read(&magnetometer, &sample);
    if (status == HAL_OK) {
        SensorStamp stamp = SensorState_Stamp(1U);
        last_sample = HAL_GetTick();
        LIS2MDL_Sample corrected;
        if (LIS2MDL_ApplyCalibration(&sample, &calibration, &corrected) != HAL_OK) {
            SensorState_WriteCompass((Compass_State){.stamp = SensorState_Stamp(0U)});
            print_text("Calibration invalid; angles unavailable\r\n");
            return;
        }
        Compass_State state = {.stamp = stamp, .calibrated = calibration.enabled};
        memcpy(state.magnetic_nt, corrected.nanotesla, sizeof(state.magnetic_nt));
        SensorState_WriteCompass(state);
        if (serial_port == NULL || last_sample - last_print < 50U)
            return;
        last_print = last_sample;
        LIS2MDL_FieldInfo info;
        (void)LIS2MDL_CalculateFieldInfo(&corrected, &info);
        char heading[16] = "NA";
        char inclination[16] = "NA";
        if (info.heading_valid != 0U) {
            long angle = lroundf(info.heading_deg * 10.0f) % 3600L;
            (void)snprintf(heading, sizeof(heading), "%ld.%lddeg", angle / 10L, angle % 10L);
        }
        if (info.inclination_valid != 0U) {
            int angle = (int)lroundf(info.inclination_deg * 10.0f);
            int magnitude = angle < 0 ? -angle : angle;
            (void)snprintf(inclination, sizeof(inclination), "%s%d.%ddeg", angle < 0 ? "-" : "",
                           magnitude / 10, magnitude % 10);
        }
        long strength = lroundf(info.strength_microtesla * 10.0f);
        char line[192];
        int length = snprintf(
            line, sizeof(line),
            "LIS2MDL X=%ld Y=%ld Z=%ld nT YawMag=%s FieldTilt=%s FieldStrength=%ld.%lduT "
            "Cal=%s\r\n",
            (long)sample.nanotesla[0], (long)sample.nanotesla[1], (long)sample.nanotesla[2],
            heading, inclination, strength / 10L, strength % 10L,
            LIS2MDL_CALIBRATION_STATE == 0U ? "UNCALIBRATED" : "FITTED_NEEDS_TURN_TEST");
        if (length > 0 && (size_t)length < sizeof(line)) {
            print_text(line);
        }
    } else if (status != HAL_BUSY || HAL_GetTick() - last_sample >= 1000U) {
        print_text("LIS2MDL read failed or data timeout; retrying\r\n");
        connected = 0U;
        SensorState_WriteCompass((Compass_State){.stamp = SensorState_Stamp(0U)});
        last_attempt = HAL_GetTick();
    }
}
