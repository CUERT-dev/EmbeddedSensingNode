#include "imu_app.h"
#include "asm330lhh_port.h"
#include "cmsis_os.h"
#include "main.h"
#include "sensor_state.h"
#include <stdio.h>
#include <string.h>

static stmdev_ctx_t imu_ctx;
static asm330lhh_port_t imu_port;

static uint8_t who_am_i = 0;
static int32_t imu_status = -1;
static uint32_t last_retry;
static uint32_t last_good_ms;

static int16_t raw_accel[3];
static int16_t raw_gyro[3];
static char tx_buf[128];

static void serial_print(const char *s);

static int32_t imu_start(void)
{
    uint8_t reset = 1U;
    if (ASM330LHH_Port_Write(&imu_port, ASM330LHH_CTRL3_C, &reset, 1U) != 0)
        return -1;
    osDelay(50);
    uint8_t ctrl3 = 0x44, ctrl4 = 0x04, ctrl9 = 0x02, pin = 0x40;
    if (ASM330LHH_Port_Write(&imu_port, ASM330LHH_CTRL3_C, &ctrl3, 1U) != 0 ||
        ASM330LHH_Port_Write(&imu_port, ASM330LHH_CTRL4_C, &ctrl4, 1U) != 0 ||
        ASM330LHH_Port_Write(&imu_port, ASM330LHH_CTRL9_XL, &ctrl9, 1U) != 0 ||
        ASM330LHH_Port_Write(&imu_port, ASM330LHH_PIN_CTRL, &pin, 1U) != 0)
        return -2;
    osDelay(20);
    if (asm330lhh_device_id_get(&imu_ctx, &who_am_i) != 0 || who_am_i != ASM330LHH_ID)
        return -3;
    if (asm330lhh_device_conf_set(&imu_ctx, PROPERTY_ENABLE) != 0 ||
        asm330lhh_i2c_interface_set(&imu_ctx, ASM330LHH_I2C_DISABLE) != 0 ||
        asm330lhh_sdo_sa0_mode_set(&imu_ctx, ASM330LHH_PULL_UP_CONNECT) != 0 ||
        asm330lhh_block_data_update_set(&imu_ctx, PROPERTY_ENABLE) != 0 ||
        asm330lhh_auto_increment_set(&imu_ctx, PROPERTY_ENABLE) != 0 ||
        asm330lhh_xl_full_scale_set(&imu_ctx, ASM330LHH_4g) != 0 ||
        asm330lhh_gy_full_scale_set(&imu_ctx, ASM330LHH_2000dps) != 0 ||
        asm330lhh_xl_data_rate_set(&imu_ctx, ASM330LHH_XL_ODR_833Hz) != 0 ||
        asm330lhh_gy_data_rate_set(&imu_ctx, ASM330LHH_GY_ODR_833Hz) != 0)
        return -4;
    uint8_t gyro_config = 0x7CU;
    if (ASM330LHH_Port_Write(&imu_port, ASM330LHH_CTRL2_G, &gyro_config, 1U) != 0)
        return -4;
    osDelay(20);
    uint8_t config[3] = {0};
    if (ASM330LHH_Port_Read(&imu_port, ASM330LHH_CTRL1_XL, config, 3U) != 0)
        return -1;
    snprintf(tx_buf, sizeof(tx_buf), "CONFIG XL=%02X G=%02X CTRL3=%02X\r\n", config[0], config[1],
             config[2]);
    serial_print(tx_buf);
    if (config[0] != 0x78U || config[1] != 0x7CU || config[2] != 0x44U)
        return -5;
    osDelay(100);
    return 0;
}

static void SWV_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    ITM->LAR = 0xC5ACCE55;

    ITM->TCR |= ITM_TCR_ITMENA_Msk;
    ITM->TER |= (1UL << 0);
}

static void serial_print(const char *s)
{
    if (s == NULL) {
        return;
    }

    (void)HAL_UART_Transmit(&hcom_uart[COM1], (const uint8_t *)s, (uint16_t)strlen(s), 100U);

    if ((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) != 0U &&
        (ITM->TCR & ITM_TCR_ITMENA_Msk) != 0U && (ITM->TER & 1U) != 0U) {
        while (*s != '\0') {
            uint32_t remaining = 10000U;
            while (ITM->PORT[0].u32 == 0U) {
                if (--remaining == 0U) {
                    return;
                }
            }
            ITM->PORT[0].u8 = (uint8_t)*s++;
        }
    }
}

void IMU_App_Init(SPI_HandleTypeDef *spi, GPIO_TypeDef *cs_port, uint16_t cs_pin)
{
    SWV_Init();
    if (ASM330LHH_Port_Init(&imu_ctx, &imu_port, spi, cs_port, cs_pin) != HAL_OK) {
        Error_Handler();
    }
    imu_status = imu_start();
    last_retry = HAL_GetTick();
    last_good_ms = last_retry;
    snprintf(tx_buf, sizeof(tx_buf), "ASM330LHH status=%ld who_am_i=0x%02X (expected 0x%02X)\r\n",
             (long)imu_status, who_am_i, ASM330LHH_ID);
    serial_print(tx_buf);
}

void IMU_App_Process(void)
{
    uint32_t now = HAL_GetTick();

    if (imu_status != 0 || who_am_i != ASM330LHH_ID) {
        if (now - last_retry < 1000U)
            return;
        last_retry = now;
        imu_status = imu_start();
        if (imu_status != 0) {
            snprintf(tx_buf, sizeof(tx_buf),
                     "ASM330LHH not ready: status=%ld who_am_i=0x%02X (expected 0x%02X)\r\n",
                     (long)imu_status, who_am_i, ASM330LHH_ID);
            serial_print(tx_buf);
            return;
        }
        last_good_ms = now;
    }

    uint8_t xl_ready = 0, gy_ready = 0;
    if (asm330lhh_xl_flag_data_ready_get(&imu_ctx, &xl_ready) != 0 ||
        asm330lhh_gy_flag_data_ready_get(&imu_ctx, &gy_ready) != 0) {
        SensorState_WriteIMU((IMU_State){.stamp = SensorState_Stamp(0U)});
        imu_status = -6;
        return;
    }

    if (xl_ready && gy_ready) {
        SensorStamp stamp = SensorState_Stamp(1U);
        if (asm330lhh_acceleration_raw_get(&imu_ctx, raw_accel) != 0 ||
            asm330lhh_angular_rate_raw_get(&imu_ctx, raw_gyro) != 0) {
            SensorState_WriteIMU((IMU_State){.stamp = SensorState_Stamp(0U)});
            imu_status = -6;
            return;
        }

        if ((raw_accel[0] == raw_accel[1] && raw_accel[1] == raw_accel[2]) ||
            (raw_gyro[0] == raw_gyro[1] && raw_gyro[1] == raw_gyro[2])) {
            if ((now - last_good_ms) > 500U) {
                SensorState_WriteIMU((IMU_State){.stamp = SensorState_Stamp(0U)});
                imu_status = -6;
            }
            return;
        }

        last_good_ms = now;

        long ax = (long)asm330lhh_from_fs4g_to_mg(raw_accel[0]);
        long ay = (long)asm330lhh_from_fs4g_to_mg(raw_accel[1]);
        long az = (long)asm330lhh_from_fs4g_to_mg(raw_accel[2]);
        long gx = (long)asm330lhh_from_fs2000dps_to_mdps(raw_gyro[0]);
        long gy = (long)asm330lhh_from_fs2000dps_to_mdps(raw_gyro[1]);
        long gz = (long)asm330lhh_from_fs2000dps_to_mdps(raw_gyro[2]);

        IMU_State sample = {.stamp = stamp,
                            .accel_mps2 = {ax * 0.00980665f, ay * 0.00980665f, az * 0.00980665f},
                            .gyro_rad_s = {gx * 0.00001745329252f, gy * 0.00001745329252f,
                                           gz * 0.00001745329252f}};
        SensorState_WriteIMU(sample);
    } else if ((now - last_good_ms) > 500U) {
        SensorState_WriteIMU((IMU_State){.stamp = SensorState_Stamp(0U)});
        imu_status = -6;
    }
}