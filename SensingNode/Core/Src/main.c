/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "gps_neo6m.h"
#include "bmi160.h"
#include <stdio.h>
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
I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
#define GPS_LINE_SIZE 128
#define DEBUG_MESSAGE_SIZE 160
#define GPS_RX_BUFFER_SIZE 1024U

uint8_t gpsLine[GPS_LINE_SIZE];
char debugMessage[DEBUG_MESSAGE_SIZE];
GPS_Data gpsData;

/* Keep receiving GPS bytes during BMI160 I2C transfers and UART output. */
static uint8_t gpsRxByte;
static volatile uint8_t gpsRxBuffer[GPS_RX_BUFFER_SIZE];
static volatile uint16_t gpsRxHead;
static volatile uint16_t gpsRxTail;
static volatile uint8_t gpsRxLost;
static uint32_t lastLedTick;
static uint32_t lastImuTick;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int __io_putchar(int ch)
{
    /* Diagnostics share the ESP32/output UART, leaving USART1 for GPS. */
    HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        uint16_t next = (uint16_t)((gpsRxHead + 1U) % GPS_RX_BUFFER_SIZE);

        if ((next != gpsRxTail) && (huart->ErrorCode == HAL_UART_ERROR_NONE))
        {
            gpsRxBuffer[gpsRxHead] = gpsRxByte;
            gpsRxHead = next;
        }
        else
        {
            gpsRxLost = 1U;
        }
        if (huart->ErrorCode == HAL_UART_ERROR_NONE)
        {
            (void)HAL_UART_Receive_IT(huart, &gpsRxByte, 1);
        }
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        gpsRxLost = 1U;
        (void)HAL_UART_AbortReceive(huart);
        __HAL_UART_CLEAR_OREFLAG(huart);
        (void)HAL_UART_Receive_IT(huart, &gpsRxByte, 1);
    }
}

uint16_t GPS_ReceiveLine(void)
{
    static uint16_t index;

    /* Reset incomplete data after a UART error or a full receive queue. */
    if (gpsRxLost)
    {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        gpsRxTail = gpsRxHead;
        gpsRxLost = 0U;
        __set_PRIMASK(primask);
        index = 0U;
    }

    while (gpsRxTail != gpsRxHead)
    {
        uint8_t receivedByte = gpsRxBuffer[gpsRxTail];
        gpsRxTail = (uint16_t)((gpsRxTail + 1U) % GPS_RX_BUFFER_SIZE);

        /* A new sentence also recovers from incomplete or oversized input. */
        if (receivedByte == '$')
        {
            index = 0U;
        }
        else if (index == 0U)
        {
            continue;
        }

        if (index >= (GPS_LINE_SIZE - 1U))
        {
            index = 0U;
            continue;
        }
        gpsLine[index++] = receivedByte;
        if (receivedByte == '\n')
        {
            uint16_t length = index;
            gpsLine[index] = '\0';
            index = 0U;
            return length;
        }
    }

    /* No complete sentence yet; allow IMU sampling and heartbeat to run. */
    return 0U;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  if (HAL_UART_Receive_IT(&huart1, &gpsRxByte, 1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint16_t lineLength = GPS_ReceiveLine();

    if (lineLength > 0)
    {
        /*
         * First print the raw sentence unchanged.
         * This confirms that UART reception works.
         */
        HAL_UART_Transmit(
            &huart2,
            gpsLine,
            lineLength,
            1000
        );

        /*
         * Pass the received sentence to the pure parser.
         */
        if (GPS_ParseNMEA((char *)gpsLine, &gpsData))
        {
            int messageLength = snprintf(
                debugMessage,
                DEBUG_MESSAGE_SIZE,
                "Parsed: lat=%.6f, lon=%.6f, fix=%d, satellites=%d\r\n",
                gpsData.latitude,
                gpsData.longitude,
                gpsData.has_fix ? 1 : 0,
                gpsData.satellites
            );

            if (messageLength > 0)
            {
                /*
                 * Prevent transmitting beyond the buffer if the
                 * formatted message was truncated.
                 */
                uint16_t transmitLength =
                    (messageLength < DEBUG_MESSAGE_SIZE)
                    ? (uint16_t)messageLength
                    : (DEBUG_MESSAGE_SIZE - 1);

                HAL_UART_Transmit(
                    &huart2,
                    (uint8_t *)debugMessage,
                    transmitLength,
                    1000
                );
            }
        }
        else
        {
            const uint8_t parserError[] =
                "Unsupported or invalid NMEA sentence\r\n";

            HAL_UART_Transmit(
                &huart2,
                (uint8_t *)parserError,
                sizeof(parserError) - 1,
                1000
            );
        }
    }

    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - lastLedTick) >= 200U)
    {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        lastLedTick = now;
    }
    if ((uint32_t)(now - lastImuTick) >= 400U)
    {
        BMI160_Data imu;
        lastImuTick = now;
        if (BMI160_ReadData(&hi2c1, &imu) == HAL_OK)
        {
            printf("ax=%d ay=%d az=%d mg | gx=%d gy=%d gz=%d dps\r\n",
                   (int)(imu.accel_x * 1000), (int)(imu.accel_y * 1000),
                   (int)(imu.accel_z * 1000), (int)imu.gyro_x,
                   (int)imu.gyro_y, (int)imu.gyro_z);
        }
        else
        {
            printf("BMI160 read FAILED\r\n");
        }
    }
  }
  /* USER CODE END 3 */
}
/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
