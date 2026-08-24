/**
  ******************************************************************************
  * @file           : can.h
  * @brief          : Header for CAN driver module.
  * @authors		: Yousef Khaled, Tawfik
  ******************************************************************************
  */
#ifndef __CAN_AUTO_MSG_H
#define __CAN_AUTO_MSG_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f1xx_hal.h"
#include <string.h>

/* Exported defines ----------------------------------------------------------*/

#define ID_NUM 8		//Number of MSG IDs
#define CAN_MSG_ID_BASE 0x100  // you MSG start
#define CAN_MSG_ID(i) 	((CAN_MSG_ID_BASE) + (i))	//should be sequential after MSG_ID1

// Tx Sense
#define IMU_X_MSG_CAN_ID 		CAN_MSG_ID(0)
#define IMU_Y_MSG_CAN_ID 		CAN_MSG_ID(1)
#define IMU_Z_MSG_CAN_ID 		CAN_MSG_ID(2)
#define GPS_LAT_LON_MSG_CAN_ID  CAN_MSG_ID(3)
#define RPM_VEL_MSG_CAN_ID      CAN_MSG_ID(4)


// Jetson Commands
#define COMMAND_MSG_CAN_ID	CAN_MSG_ID(5)

// CAN command format
#define THORRLE_CAN_BYTE_POSITION	(0) // first Byte
#define STEER_CAN_BYTE_POSITION  	(1) // second Byte
#define BRAKE_CAN_BYTE_POSITION 	(2) // third Byte


/*	Filter Masks	*/
#define CAN_FILTER_SHIFT 5

// CAN FRAME capacity
#define CAN_MAX_FRAME	(8) // bytes

/* Find the number of bits needed to cover ID_NUM IDs */
#if (ID_NUM <= 1)
    #define CAN_ID_BITS 0
#elif (ID_NUM <= 2)
    #define CAN_ID_BITS 1
#elif (ID_NUM <= 4)
    #define CAN_ID_BITS 2
#elif (ID_NUM <= 8)
    #define CAN_ID_BITS 3
#elif (ID_NUM <= 16)
    #define CAN_ID_BITS 4
#elif (ID_NUM <= 32)
    #define CAN_ID_BITS 5
#else
    #error "Too many CAN IDs for single filter"
#endif

/* Generate mask based on how many bits we need to leave open */
#define CAN_FILTER_MASK  (0x7FF & ~((1 << CAN_ID_BITS) - 1))

/* Exported variables --------------------------------------------------------*/
extern CAN_HandleTypeDef hcan; /* Exposed in case HAL needs it elsewhere */

// class
// Queue Buffer
#define CAN_QUEUE_SIZE   64
typedef struct
{
    uint32_t id;
    uint8_t dlc;
    uint8_t data[CAN_MAX_FRAME];
} CAN_Frame_t;


/* Exported functions prototypes ---------------------------------------------*/
/**
  * @brief CAN Initialization Function
  * @param None
  * @retval None
  */
void CAN_Drv_Init(void);

/**
  * @brief  Start the CAN module.
  * @param  hcan pointer to an CAN_HandleTypeDef structure that contains
  * the configuration information for the specified CAN.
  * @retval HAL status
  */
void CAN_Drv_Start(void);

/**
  * @brief Transmits a CAN message dynamically
  * @param size: Buffer size (Max CAN_MAX_FRAME bytes)
  * @param Msg_ID: Standard CAN ID
  * @param Data_buf: Pointer to the data array
  * @retval HAL_StatusTypeDef status of the transmission
  */
HAL_StatusTypeDef CAN_Drv_Transmit_Data(uint8_t size_in_byte, uint32_t Msg_ID, uint8_t *Data_buf);

/**
  * @brief Receives a CAN message using queue
  * @param frame: queue can frame
  * @retval HAL_StatusTypeDef status of the receiver
  */
uint8_t CAN_Read_Queue(CAN_Frame_t *frame);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_AUTO_MSG_H */
