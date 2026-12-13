/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * File Name          : app_freertos.c
 * Description        : Code for freertos applications
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "main.h"
#include "task.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "fusion_app.h"
#include "gnss_app.h"
#include "i2c.h"
#include "imu_app.h"
#include "magnetometer_monitor.h"
#include "sensor_dma.h"
#include "sensor_state.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
/* USER CODE END Variables */
osThreadId defaultTaskHandle;
osThreadId gnssTaskHandle;
osThreadId imuTaskHandle;
osThreadId CompassTaskHandle;
osThreadId fusionTaskHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void StartGNSS_Task(void const *argument);
void StartIMU_Task(void const *argument);
void StartFusion_Task(void const *argument);
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const *argument);
void StartGNSS_Task(void const *argument);
void StartIMU_Task(void const *argument);
void StartCompass_Task(void const *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
 * @brief  FreeRTOS initialization
 * @param  None
 * @retval None
 */
void MX_FREERTOS_Init(void)
{
    /* USER CODE BEGIN Init */
    SensorState_Init();
    SensorDMA_Init();

    /* USER CODE END Init */

    /* USER CODE BEGIN RTOS_MUTEX */
    /* add mutexes, ... */
    /* USER CODE END RTOS_MUTEX */

    /* USER CODE BEGIN RTOS_SEMAPHORES */
    /* add semaphores, ... */
    /* USER CODE END RTOS_SEMAPHORES */

    /* USER CODE BEGIN RTOS_TIMERS */
    /* start timers, add new ones, ... */
    /* USER CODE END RTOS_TIMERS */

    /* USER CODE BEGIN RTOS_QUEUES */
    /* add queues, ... */
    /* USER CODE END RTOS_QUEUES */

    /* Create the thread(s) */
    /* definition and creation of defaultTask */
    osThreadDef(defaultTask, StartDefaultTask, osPriorityLow, 0, 768);
    defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

    /* definition and creation of gnssTask */
    osThreadDef(gnssTask, StartGNSS_Task, osPriorityBelowNormal, 0, 768);
    gnssTaskHandle = osThreadCreate(osThread(gnssTask), NULL);

    /* definition and creation of imuTask */
    osThreadDef(imuTask, StartIMU_Task, osPriorityRealtime, 0, 512);
    imuTaskHandle = osThreadCreate(osThread(imuTask), NULL);

    /* definition and creation of CompassTask */
    osThreadDef(CompassTask, StartCompass_Task, osPriorityAboveNormal, 0, 512);
    CompassTaskHandle = osThreadCreate(osThread(CompassTask), NULL);
    osThreadDef(fusionTask, StartFusion_Task, osPriorityNormal, 0, 512);
    fusionTaskHandle = osThreadCreate(osThread(fusionTask), NULL);

    /* USER CODE BEGIN RTOS_THREADS */
    if (!defaultTaskHandle || !gnssTaskHandle || !imuTaskHandle || !CompassTaskHandle ||
        !fusionTaskHandle)
        Error_Handler();
    /* USER CODE END RTOS_THREADS */
}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
 * @brief  Function implementing the defaultTask thread.
 * @param  argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const *argument)
{
    /* USER CODE BEGIN StartDefaultTask */
    (void)argument;

    /* Infinite loop */
    for (;;) {
        IMU_State imu = SensorState_ReadIMU();
        Compass_State compass = SensorState_ReadCompass();
        GNSS_State gnss = SensorState_ReadGNSS();
        Fusion_State fusion = SensorState_ReadFusion();
        printf(
            "IMU [%lu/%u] Accel(m/s2) X=%.3f Y=%.3f Z=%.3f | Gyro(rad/s) X=%.4f Y=%.4f Z=%.4f\r\n",
            (unsigned long)imu.stamp.sequence, (unsigned)imu.stamp.valid, (double)imu.accel_mps2[0],
            (double)imu.accel_mps2[1], (double)imu.accel_mps2[2], (double)imu.gyro_rad_s[0],
            (double)imu.gyro_rad_s[1], (double)imu.gyro_rad_s[2]);
        printf("COMPASS [%lu/%u] Magnetic(uT) X=%.3f Y=%.3f Z=%.3f | Calibrated=%u\r\n",
               (unsigned long)compass.stamp.sequence, (unsigned)compass.stamp.valid,
               compass.magnetic_nt[0] / 1000.0, compass.magnetic_nt[1] / 1000.0,
               compass.magnetic_nt[2] / 1000.0, (unsigned)compass.calibrated);
        printf("GNSS [%lu/%u] Lat=%.6f Lon=%.6f | Speed=%.2f m/s | Dist=%.2f m | Course=%.2f deg | "
               "Sats=%d Fix=%u HDOP=%.2f UTC=%02lu:%02lu:%02lu\r\n",
               (unsigned long)gnss.stamp.sequence, (unsigned)gnss.stamp.valid, gnss.latitude_deg,
               gnss.longitude_deg, (double)gnss.speed_mps, (double)gnss.distance_m,
               (double)gnss.course_deg, (int)gnss.satellites, (unsigned)gnss.fix_quality,
               (double)gnss.hdop, (unsigned long)(gnss.utc / 3600U),
               (unsigned long)((gnss.utc % 3600U) / 60U), (unsigned long)(gnss.utc % 60U));
        printf("FUSION [%lu/%u] Vel=%.2f m/s | IMU_Vel=%.2f m/s | Dist=%.2f m | IMU=%u GNSS=%u "
               "Stat=%u\r\n\r\n",
               (unsigned long)fusion.stamp.sequence, (unsigned)fusion.stamp.valid,
               (double)fusion.velocity_mps, (double)fusion.imu_velocity_mps,
               (double)fusion.distance_m, (unsigned)fusion.imu_ok, (unsigned)fusion.gnss_ok,
               (unsigned)fusion.stationary);
        osDelay(500);
    }
    /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartGNSS_Task */
/**
 * @brief Function implementing the gnssTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartGNSS_Task */
void StartGNSS_Task(void const *argument)
{
    /* USER CODE BEGIN StartGNSS_Task */
    (void)argument;

    GNSS_App_Init();

    /* Infinite loop */
    for (;;) {
        GNSS_App_Process();
        osDelay(1);
    }
    /* USER CODE END StartGNSS_Task */
}

/* USER CODE BEGIN Header_StartIMU_Task */
/**
 * @brief Function implementing the imuTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartIMU_Task */
void StartIMU_Task(void const *argument)
{
    /* USER CODE BEGIN StartIMU_Task */
    (void)argument;

    /* Initialize IMU using SPI1 and its chip-select pin */
    IMU_App_Init(&hspi1, GPIOB, GPIO_PIN_5);

    TickType_t lastWake = xTaskGetTickCount();
    /* Infinite loop */
    for (;;) {
        IMU_App_Process();
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(2));
        if ((TickType_t)(xTaskGetTickCount() - lastWake) >= pdMS_TO_TICKS(2))
            lastWake = xTaskGetTickCount();
    }
    /* USER CODE END StartIMU_Task */
}

/* USER CODE BEGIN Header_StartCompass_Task */
/**
 * @brief Function implementing the CompassTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartCompass_Task */
void StartCompass_Task(void const *argument)
{
    /* USER CODE BEGIN StartCompass_Task */
    (void)argument;

    MagnetometerMonitor_Init(&hi2c1, NULL);
    TickType_t lastWake = xTaskGetTickCount();

    /* Infinite loop */
    for (;;) {
        MagnetometerMonitor_Process();
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(10));
        if ((TickType_t)(xTaskGetTickCount() - lastWake) >= pdMS_TO_TICKS(10))
            lastWake = xTaskGetTickCount();
    }
    /* USER CODE END StartCompass_Task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void StartFusion_Task(void const *argument)
{
    (void)argument;

    Fusion_App_Init();
    TickType_t lastWake = xTaskGetTickCount();

    for (;;) {
        Fusion_App_Process();
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(10));
        if ((TickType_t)(xTaskGetTickCount() - lastWake) >= pdMS_TO_TICKS(10))
            lastWake = xTaskGetTickCount();
    }
}
/* USER CODE END Application */
