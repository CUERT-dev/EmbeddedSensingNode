/**
  ******************************************************************************
  * @file           : can.c
  * @brief          : CAN driver implementation file.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "CAN_AUTO_MSG.h"
#include "main.h" /* For Error_Handler() */

/* Private variables ---------------------------------------------------------*/
#define CAN_TX_WAIT_TIMEOUT_MS  (5U)

/* (3) Create Tx */
static CAN_TxHeaderTypeDef TxHeader;

/* (4) Create Mailbox to send the data */
static uint32_t TxMailbox;

/* (5) Create queue buffers to receive */
volatile CAN_Frame_t canQueue[CAN_QUEUE_SIZE];

// buffer parameters
volatile uint8_t qHead = 0;
volatile uint8_t qTail = 0;
volatile uint8_t qCount = 0;

/* Function implementations --------------------------------------------------*/

/**
  * @brief CAN Initialization Function
  */
void CAN_Drv_Init(void)
{

    /* 2. Configure CAN Filters for ID_NUM IDs */
    CAN_FilterTypeDef canfilterconfig;
    canfilterconfig.FilterActivation = CAN_FILTER_ENABLE;
    canfilterconfig.FilterBank = 10;
    canfilterconfig.FilterFIFOAssignment = CAN_FILTER_FIFO1;

    /* Set Filter ID to MSG_ID1, shifted left by CAN_FILTER_SHIFT for Standard IDs */
    canfilterconfig.FilterIdHigh = (CAN_MSG_ID_BASE << CAN_FILTER_SHIFT);
    canfilterconfig.FilterIdLow  = 0x0000;

    /* Set Mask to CAN_FILTER_MASK, shifted left by CAN_FILTER_SHIFT.
     *          * Accept block of IDs starting at CAN_MSG_ID_BASE  */
    canfilterconfig.FilterMaskIdHigh = (CAN_FILTER_MASK << CAN_FILTER_SHIFT);
    canfilterconfig.FilterMaskIdLow  = 0x0000;

    canfilterconfig.FilterMode = CAN_FILTERMODE_IDMASK;
    canfilterconfig.FilterScale = CAN_FILTERSCALE_32BIT;
    canfilterconfig.SlaveStartFilterBank = 0;

    if (HAL_CAN_ConfigFilter(&hcan, &canfilterconfig) != HAL_OK)
    {
    	Error_Handler();
    }

    /* 3. Configure standard TX Header parameters */
    TxHeader.ExtId = 0;
    TxHeader.IDE = CAN_ID_STD;
    TxHeader.RTR = CAN_RTR_DATA;
    TxHeader.TransmitGlobalTime = DISABLE;
}

/**
  * @brief Starts the CAN peripheral and enables interrupts
  */
void CAN_Drv_Start(void)
{
    if (HAL_CAN_Start(&hcan) != HAL_OK)
    {
        Error_Handler();
    }
    /* (7) Activate the notification of receiving data */
    HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO1_MSG_PENDING);
}

HAL_StatusTypeDef CAN_Drv_Transmit_Data(uint8_t size_in_byte, uint32_t Msg_ID, uint8_t *Data_buf)
{
    uint32_t start_tick;

    /* Safety check to prevent hardware fault */
    if (size_in_byte > CAN_MAX_FRAME || Msg_ID > 0x7FF)
    {
        return HAL_ERROR;
    }

    /* Set the dynamic configurations */
    TxHeader.DLC = size_in_byte;
    TxHeader.StdId = Msg_ID;

    start_tick = HAL_GetTick();
    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0U)
    {
        if ((HAL_GetTick() - start_tick) >= CAN_TX_WAIT_TIMEOUT_MS)
        {
            return HAL_TIMEOUT;
        }
    }

    return HAL_CAN_AddTxMessage(&hcan, &TxHeader, Data_buf, &TxMailbox);
}

uint8_t CAN_Read_Queue(CAN_Frame_t *frame)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    if (qCount == 0U)
    {
        __set_PRIMASK(primask);
        return 0U;
    }

    *frame = canQueue[qTail];

    qTail = (qTail + 1) % CAN_QUEUE_SIZE;
    qCount--;

    __set_PRIMASK(primask);

    return 1U;
}

/**
  * @brief Rx FIFO 1 Message Pending Callback (Overrides HAL weak function)
  */
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rxHeader;
    uint8_t rxData[CAN_MAX_FRAME];
    uint8_t frame_queued = 0U;

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO1) > 0)
    {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1, &rxHeader, rxData) == HAL_OK)
        {
            if (qCount < CAN_QUEUE_SIZE)
            {
                canQueue[qHead].id  = rxHeader.StdId;
                canQueue[qHead].dlc = rxHeader.DLC;

                memcpy((void*)canQueue[qHead].data, rxData, CAN_MAX_FRAME);

                qHead = (qHead + 1) % CAN_QUEUE_SIZE;
                qCount++;
                frame_queued = 1U;
            }
            else
            {
                // queue full -> drop oldest or ignore
            }
        }
    }

    (void)frame_queued;
}
