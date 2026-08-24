/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body (Bare-Metal Sensing Node)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "API_GPS.h"
#include "CAN_AUTO_MSG.h"
#include "UART_PRINT.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "UartRingbuffer.h"
#include "API_IMU.h"
#include "RPM.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MAIN_DEBUG	0 		//1 print else no print
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
// Feed mode
#define NO_FEED		0
#define ADC_FEED	1
#define FEED_MODE	NO_FEED

// Car mode
#define MANUAL_MODE 0
#define AUTO_MODE 	1

#define APP_CAN_TX_INTERFRAME_DELAY_MS    (1U)
#define APP_RPM_TASK_PERIOD_MS            (10U)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan;
I2C_HandleTypeDef hi2c1;
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart2_rx;

/* USER CODE BEGIN PV */
// Global IMU variables
float ax = 0, ay = 10.5, az = 20.7;
float gx = 100, gy = 115.5, gz = 120.7;

// CAN
CAN_Frame_t rxFrame;
volatile uint8_t can_tx_flag = 0U;

// Throttle
int8_t throttle_percent=0;
uint8_t uart_throttle_packet = 0;
volatile uint8_t car_mode = AUTO_MODE;

// RPM
float RPM = 0.0f;
float average = 0.0f;

// Loop Timers
uint32_t last_imu_tick = 0;
uint32_t last_rpm_tick = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_CAN_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART3_UART_Init(void);

/* USER CODE BEGIN PFP */
void CAN_Print_Error_Status(void)
{
#if MAIN_DEBUG == 1
    uint32_t esr = CAN1->ESR;
    uint8_t tec  = (esr >> 16) & 0xFF;   // Transmit Error Counter
    uint8_t rec  = (esr >> 8)  & 0xFF;   // Receive Error Counter
    uint8_t boff = (esr >> 2) & 0x01;    // Bus-Off
    uint8_t epvf = (esr >> 1) & 0x01;    // Error Passive
    uint8_t ewgf = (esr >> 0) & 0x01;    // Error Warning

    uart_printf("CAN STATUS:\n");
    uart_printf("TEC  : %d\n", tec);
    uart_printf("REC  : %d\n", rec);
    uart_printf("BOFF : %d\n", boff);
    uart_printf("EPVF : %d\n", epvf);
    uart_printf("EWGF : %d\n", ewgf);
    uart_printf("---------------------\n");
#endif
}

// Sends Two floats
static HAL_StatusTypeDef CAN_Send_2Float(uint32_t id, float f1, float f2)
{
    uint8_t buf[8];
    memcpy(&buf[0], &f1, 4);
    memcpy(&buf[4], &f2, 4);
    return CAN_Drv_Transmit_Data(8, id, buf);
}

static void App_SendSensingCanFrames(void)
{
	CAN_Print_Error_Status();

	if (CAN_Send_2Float(IMU_X_MSG_CAN_ID, ax, gx) == HAL_OK) {
		#if MAIN_DEBUG == 1
			//uart_printf("TX IMU X: ax=%.2f gx=%.2f\n", ax, gx);
		#endif
	} else {
		#if MAIN_DEBUG == 1
			uart_printf("IMU X Not Transmitted\n");
		#endif
	}

	HAL_Delay(APP_CAN_TX_INTERFRAME_DELAY_MS);

	if (CAN_Send_2Float(IMU_Y_MSG_CAN_ID, ay, gy) == HAL_OK) {
		#if MAIN_DEBUG == 1
			//uart_printf("TX IMU Y: ay=%.2f gy=%.2f\n", ay, gy);
		#endif
	} else {
		#if MAIN_DEBUG == 1
			uart_printf("IMU Y Not Transmitted\n");
		#endif
	}

	HAL_Delay(APP_CAN_TX_INTERFRAME_DELAY_MS);

	if (CAN_Send_2Float(IMU_Z_MSG_CAN_ID, az, gz) == HAL_OK) {
		#if MAIN_DEBUG == 1
			//uart_printf("TX IMU Z: az=%.2f gz=%.2f\n", az, gz);
		#endif
	} else {
		#if MAIN_DEBUG == 1
			uart_printf("IMU Z Not Transmitted\n");
		#endif
	}

	HAL_Delay(APP_CAN_TX_INTERFRAME_DELAY_MS);

	if (CAN_Send_2Float(GPS_LAT_LON_MSG_CAN_ID, gps_lat, gps_lon) == HAL_OK) {
		#if MAIN_DEBUG == 1
			//uart_printf("TX GPS: lat=%.8f lon=%.8f\n", gps_lat, gps_lon);
		#endif
	} else {
		#if MAIN_DEBUG == 1
			uart_printf("GPS LAT Not Transmitted\n");
		#endif
	}

	HAL_Delay(APP_CAN_TX_INTERFRAME_DELAY_MS);

	float current_pulses = RPM_Get_Pulses();

	if (CAN_Send_2Float(RPM_VEL_MSG_CAN_ID, average, current_pulses) == HAL_OK) {
		#if MAIN_DEBUG == 1
			//uart_printf("TX RPM & VEL: rpm=%.2f vel=%.2f Km/h\n", average, gps_speed_kmh);
		#endif
	} else {
		#if MAIN_DEBUG == 1
			uart_printf("RPM & VEL Not Transmitted\n");
		#endif
	}
}
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_DMA_Init();
  MX_CAN_Init();
  MX_USART2_UART_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_I2C1_Init();
  MX_USART3_UART_Init();

  /* USER CODE BEGIN 2 */
  API_GPS_Init();
  API_IMU_init();
  RPM_Init();

  #if MAIN_DEBUG == 1
	  uart_printf("\r\n-----------------------------------\r\n");
	  uart_printf("System starting... Bare-Metal Mode\r\n");
	  uart_printf("Don't Forget Pull up ;)\r");
	  uart_printf("Listening for GPS on USART...\r\n");
	  uart_printf("Waiting for Jetson Boot\r\n");
	  uart_printf("-----------------------------------\r\n\n");
  #endif

  HAL_Delay(5000); // jetson boot wait

  #if MAIN_DEBUG == 1
	  uart_printf("Jetson booted\n");
  #endif

  CAN_Drv_Init();
  CAN_Drv_Start();

  #if MAIN_DEBUG == 1
	  uart_printf("\r\n-----------------------------------\r\n");
	  uart_printf("CAN Functions initialized\r\n");
	  uart_printf("-----------------------------------\r\n\n");
  #endif

  Ringbuf_init();
  HAL_TIM_Base_Start_IT(&htim1); // Start CAN TX Heartbeat
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      uint32_t now = HAL_GetTick();

      // 1. Process GPS Data (Continuous non-blocking drain)
      if (IsDataAvailable())
      {
          uint8_t incoming_byte = (uint8_t)Uart_read();
          API_GPS_Update(&incoming_byte, 1U);
      }

      // 2. Process IMU Data
      if ((now - last_imu_tick) >= IMU_Update_Rate)
      {
          last_imu_tick = now;
          API_IMU_read(&ax, &ay, &az, &gx, &gy, &gz);
      }

      // 3. Process RPM Data
      if ((now - last_rpm_tick) >= APP_RPM_TASK_PERIOD_MS)
      {
          last_rpm_tick = now;
          RPM_Get_Readings(&RPM, &average);
          RPM = RPM * WHEEL_RATIO;
          average = average * WHEEL_RATIO;
      }

      // 4. Handle CAN Transmission Flag
      if (can_tx_flag != 0U)
      {
          can_tx_flag = 0U;
          App_SendSensingCanFrames();
      }

    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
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

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN Initialization Function
  */
static void MX_CAN_Init(void)
{
  hcan.Instance = CAN1;
  hcan.Init.Prescaler = 18;
  hcan.Init.Mode = CAN_MODE_NORMAL;
  hcan.Init.SyncJumpWidth = CAN_SJW_2TQ;
  hcan.Init.TimeSeg1 = CAN_BS1_2TQ;
  hcan.Init.TimeSeg2 = CAN_BS2_1TQ;
  hcan.Init.TimeTriggeredMode = DISABLE;
  hcan.Init.AutoBusOff = ENABLE;
  hcan.Init.AutoWakeUp = DISABLE;
  hcan.Init.AutoRetransmission = DISABLE;
  hcan.Init.ReceiveFifoLocked = DISABLE;
  hcan.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  */
static void MX_I2C1_Init(void)
{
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
}

/**
  * @brief TIM1 Initialization Function
  */
static void MX_TIM1_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 7200-1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 1000 -1;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM3 Initialization Function
  */
static void MX_TIM3_Init(void)
{
  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART2 Initialization Function
  */
static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 9600;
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
}

/**
  * @brief USART3 Initialization Function
  */
static void MX_USART3_UART_Init(void)
{
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 9600;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{
  __HAL_RCC_DMA1_CLK_ENABLE();
  HAL_NVIC_SetPriority(DMA1_Channel6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel6_IRQn);
}

/**
  * @brief GPIO Initialization Function
  */
static void MX_GPIO_Init(void)
{
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if(htim->Instance == TIM1)
    {
        can_tx_flag = 1U;
    }
}
/* USER CODE END 4 */

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif /* USE_FULL_ASSERT */
