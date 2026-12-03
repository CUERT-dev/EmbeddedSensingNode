
#include "gnss1a1_gnss.h"
#include "gnss_parser.h"

//#include "usart.h"
#include <string.h>
#include "main.h"

static GNSSParser_Data_t gnss_data;

/* Initialize the GNSS driver and parser */
void GNSS_App_Init(void)
{
    if (GNSS_PARSER_Init(&gnss_data) != GNSS_PARSER_OK)
    {
        Error_Handler();
    }

    if (GNSS1A1_GNSS_Init(GNSS1A1_TESEO_LIV3F) != 0)
    {
        Error_Handler();
    }
}

/* Process one available GNSS message */
void GNSS_App_Process(void)
{
    const GNSS1A1_GNSS_Msg_t *msg;

    msg = GNSS1A1_GNSS_GetMessage(
        GNSS1A1_TESEO_LIV3F
    );

    if (msg == NULL)
    {
        return;
    }

    // /* 1. Send raw NMEA data to the PC Serial Monitor */
    // HAL_UART_Transmit(
    //     &huart2,
    //     msg->buf,
    //     msg->len,
    //     100
    // );

    /* 2. Check the NMEA checksum */
    if (GNSS_PARSER_CheckSanity(
            msg->buf,
            msg->len) == GNSS_PARSER_OK)
    {
        /* 3. Identify and parse GGA */
        if ((msg->len >= 6U) &&
            ((strncmp((char *)msg->buf, "$GNGGA", 6) == 0) ||
             (strncmp((char *)msg->buf, "$GPGGA", 6) == 0)))
        {
            GNSS_PARSER_ParseMsg(
                &gnss_data,
                GPGGA,
                msg->buf
            );
        }

        /* 4. Identify and parse RMC */
        else if ((msg->len >= 6U) &&
                 ((strncmp((char *)msg->buf, "$GNRMC", 6) == 0) ||
                  (strncmp((char *)msg->buf, "$GPRMC", 6) == 0)))
        {
            GNSS_PARSER_ParseMsg(
                &gnss_data,
                GPRMC,
                msg->buf
            );
        }
    }

    /* 5. Release the queue message */
    GNSS1A1_GNSS_ReleaseMessage(
        GNSS1A1_TESEO_LIV3F,
        msg
    );
}

