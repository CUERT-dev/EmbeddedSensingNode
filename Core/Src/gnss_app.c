#include "gnss_app.h"
#include "gnss1a1_gnss.h"
#include "gnss_parser.h"
#include "main.h"
#include <string.h>

static GNSSParser_Data_t gnss_data;
static uint32_t last_message;

static double decimal_degrees(double nmea, uint8_t hemisphere)
{
    int degrees = (int)(nmea / 100.0);
    double value = degrees + (nmea - degrees * 100.0) / 60.0;
    return (hemisphere == 'S' || hemisphere == 'W') ? -value : value;
}

void GNSS_App_Init(void)
{
    if (GNSS_PARSER_Init(&gnss_data) != GNSS_PARSER_OK ||
        GNSS1A1_GNSS_Init(GNSS1A1_TESEO_LIV3F) != BSP_ERROR_NONE) {
        printf("GPS initialization failed\r\n");
        Error_Handler();
    }
    last_message = HAL_GetTick();
    printf("GPS ready: USART1 9600 baud; waiting for NMEA/fix\r\n");
}

void GNSS_App_Process(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const GNSS1A1_GNSS_Msg_t *msg = GNSS1A1_GNSS_GetMessage(GNSS1A1_TESEO_LIV3F);
    __set_PRIMASK(primask);

    if (msg == NULL) {
        if (HAL_GetTick() - last_message >= 5000U) {
            printf("GPS: no NMEA received; check power and UART jumpers/wiring\r\n");
            last_message = HAL_GetTick();
        }
        return;
    }

    if (!(msg->len >= 7U && msg->buf[msg->len - 2U] == '\r' &&
          msg->buf[msg->len - 1U] == '\n' &&
          GNSS_PARSER_CheckSanity(msg->buf, msg->len) == GNSS_PARSER_OK)) {
        printf("GPS: dropped msg len=%u\r\n", (unsigned)msg->len);
        last_message = HAL_GetTick();
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        GNSS1A1_GNSS_ReleaseMessage(GNSS1A1_TESEO_LIV3F, msg);
        __set_PRIMASK(pm);
        return;
    }

    if (msg->len >= 7U && msg->buf[msg->len - 2U] == '\r' && msg->buf[msg->len - 1U] == '\n' &&
        GNSS_PARSER_CheckSanity(msg->buf, msg->len) == GNSS_PARSER_OK) {
        last_message = HAL_GetTick();
        HAL_UART_Transmit(&hcom_uart[COM1], msg->buf, msg->len, 100);
        if (strncmp((char *)msg->buf, "$GNGGA", 6) == 0 ||
            strncmp((char *)msg->buf, "$GPGGA", 6) == 0) {
            if (GNSS_PARSER_ParseMsg(&gnss_data, GPGGA, msg->buf) == GNSS_PARSER_OK) {
                printf("GPS fix=%u satellites=%d\r\n", gnss_data.gpgga_data.valid,
                       gnss_data.gpgga_data.sats);
            }
        } else if (strncmp((char *)msg->buf, "$GNRMC", 6) == 0 ||
                   strncmp((char *)msg->buf, "$GPRMC", 6) == 0) {
            if (GNSS_PARSER_ParseMsg(&gnss_data, GPRMC, msg->buf) == GNSS_PARSER_OK) {
                const GPRMC_Info_t *rmc = &gnss_data.gprmc_data;
                if (rmc->status == 'A') {
                    printf("GPS UTC=%02d:%02d:%02d lat=%.6f lon=%.6f speed=%.2f km/h\r\n",
                           rmc->utc.hh, rmc->utc.mm, rmc->utc.ss,
                           decimal_degrees(rmc->xyz.lat, rmc->xyz.ns),
                           decimal_degrees(rmc->xyz.lon, rmc->xyz.ew), rmc->speed * 1.852);
                } else if ((rmc->xyz.ns == 'N' || rmc->xyz.ns == 'S') &&
                           (rmc->xyz.ew == 'E' || rmc->xyz.ew == 'W')) {
                    printf("GPS: waiting for satellite fix (lat=%.6f lon=%.6f)\r\n",
                           decimal_degrees(rmc->xyz.lat, rmc->xyz.ns),
                           decimal_degrees(rmc->xyz.lon, rmc->xyz.ew));
                } else {
                    printf("GPS: waiting for satellite fix\r\n");
                }
            }
        }
    }

    primask = __get_PRIMASK();
    __disable_irq();
    GNSS1A1_GNSS_ReleaseMessage(GNSS1A1_TESEO_LIV3F, msg);
    __set_PRIMASK(primask);
}
