#include "UART_RX.h"

uint8_t UART_Get_Received_Int(int8_t *value)
{
    static uint8_t state = 0;	// 0 = wait header, 1 = receive data

    uint8_t byte;

    // Check if a byte is received (non-blocking) and get all the bytes
    while (HAL_UART_Receive(&RXUART, &byte, 1, 10) == HAL_OK)
    {
        switch (state)
        {
            case 0: // wait header
                if (byte == UART_HEADER)
                {
                    state = 1;
                }
                break;

            case 1: // receive data
            	 //  KEY FIX
            	 if (byte == UART_HEADER)
            	 {
            		 // restart (we got a new header)
            	     state = 1;
            	     break;
            	 }

                *value = (int8_t)byte;
                state = 0; // reset for next packet
                return 1; // data ready
        }
    }

    return 0;
}

uint8_t UART_Get_Received_Float(float *value)
{
    static uint8_t state = 0;   // 0 = wait header, 1 = receive data
    static uint8_t index = 0;
    static uint8_t buffer[4];

    uint8_t byte;

    // Check if a byte is received (non-blocking) and get all the bytes
    while (HAL_UART_Receive(&RXUART, &byte, 1, 10) == HAL_OK)
    {
        switch (state)
        {
            case 0: // wait header
                if (byte == UART_HEADER)
                {
                    index = 0;
                    state = 1;
                }
                break;

            case 1: // receive 4 bytes of float

                // KEY FIX
                if (byte == UART_HEADER && index == 0)
                {
                    // restart if new header comes before data starts
                    state = 1;
                    index = 0;
                    break;
                }

                buffer[index++] = byte;

                if (index == 4)
                {
                    memcpy(value, buffer, 4);

                    state = 0; // reset for next packet
                    index = 0;
                    return 1;  // data ready
                }

                break;
        }
    }

    return 0;
}
