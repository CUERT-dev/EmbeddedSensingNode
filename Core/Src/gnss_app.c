#include "gnss_app.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include "gnss_parser.h"
#include "main.h"
#include "sensor_state.h"
#include <string.h>

static GNSSParser_Data_t gnss_data;
static uint8_t dma_buf[512], sentence[160];
static uint16_t read_pos, len;
static TaskHandle_t gnss_task;
static volatile uint8_t rx_error;
static SensorStamp arrival;
static volatile uint32_t idle_ms, idle_cycles;
static uint8_t ready;
static GNSS_State state;

static double decimal_degrees(double nmea, uint8_t hemisphere)
{
    int degrees = (int)(nmea / 100.0);
    double value = degrees + (nmea - degrees * 100.0) / 60.0;
    return (hemisphere == 'S' || hemisphere == 'W') ? -value : value;
}


void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    (void)size;
    if (huart->Instance != USART1 || gnss_task == NULL) return;
    idle_ms = HAL_GetTick();
    idle_cycles = DWT->CYCCNT;
    BaseType_t wake = pdFALSE;
    vTaskNotifyGiveFromISR(gnss_task, &wake);
    portYIELD_FROM_ISR(wake);
}
void GNSS_DMA_Error(void)
{
    rx_error = 1U;
    if (gnss_task != NULL) {
        BaseType_t wake = pdFALSE;
        vTaskNotifyGiveFromISR(gnss_task, &wake);
        portYIELD_FROM_ISR(wake);
    }
}

void GNSS_App_Init(void)
{
    gnss_task = xTaskGetCurrentTaskHandle();
    ready = GNSS_PARSER_Init(&gnss_data) == GNSS_PARSER_OK;
    if (ready) ready = HAL_UARTEx_ReceiveToIdle_DMA(&huart1, dma_buf, sizeof dma_buf) == HAL_OK;
}

static void parse_sentence(void)
{
    if (len >= 7U && sentence[len - 2U] == '\r' && sentence[len - 1U] == '\n' &&
        GNSS_PARSER_CheckSanity(sentence, len) == GNSS_PARSER_OK) {
    
        if (strncmp((char *)sentence, "$GNGGA", 6) == 0 ||
            strncmp((char *)sentence, "$GPGGA", 6) == 0) {
            if (GNSS_PARSER_ParseMsg(&gnss_data, GPGGA, sentence) == GNSS_PARSER_OK) {
                state.fix_quality = gnss_data.gpgga_data.valid;
                state.satellites = gnss_data.gpgga_data.sats;
                state.hdop = gnss_data.gpgga_data.acc;
                if (!state.fix_quality) {
                    state.stamp.valid = 0U;
                    SensorState_WriteGNSS(state);
                }
            }
        } else if (strncmp((char *)sentence, "$GNRMC", 6) == 0 ||
                   strncmp((char *)sentence, "$GPRMC", 6) == 0) {
            if (GNSS_PARSER_ParseMsg(&gnss_data, GPRMC, sentence) == GNSS_PARSER_OK) {
                const GPRMC_Info_t *rmc = &gnss_data.gprmc_data;
                state.stamp = arrival;
                state.stamp.valid = rmc->status == 'A' && state.fix_quality != 0U;
                state.utc = (uint32_t)rmc->utc.hh * 3600U + (uint32_t)rmc->utc.mm * 60U + (uint32_t)rmc->utc.ss;
                if (state.stamp.valid) {
                    state.latitude_deg = decimal_degrees(rmc->xyz.lat, rmc->xyz.ns);
                    state.longitude_deg = decimal_degrees(rmc->xyz.lon, rmc->xyz.ew);
                    state.speed_mps = rmc->speed * 0.514444f;
                    state.course_deg = rmc->trackgood;
                }
                SensorState_WriteGNSS(state);

            }
        }
    }

}

void GNSS_App_Process(void)
{
    (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
    if (rx_error || !ready) {
        rx_error = 0U;
        (void)HAL_UART_AbortReceive(&huart1);
        read_pos = len = 0;
        ready = HAL_UARTEx_ReceiveToIdle_DMA(&huart1, dma_buf, sizeof dma_buf) == HAL_OK;
        state.stamp.valid = 0U;
        SensorState_WriteGNSS(state);
        return;
    }
    uint16_t end = (uint16_t)((sizeof dma_buf - __HAL_DMA_GET_COUNTER(huart1.hdmarx)) % sizeof dma_buf);
    while (read_pos != end) {
        uint8_t b = dma_buf[read_pos];
        read_pos = (uint16_t)((read_pos + 1U) % sizeof dma_buf);
        if (b == '$') {
            len = 0;
            arrival = (SensorStamp){.timestamp_ms=idle_ms, .cycles=idle_cycles};
        } else if (len == 0U) continue;
        if (len >= sizeof sentence - 1U) { len = 0; continue; }
        sentence[len++] = b;
        if (b == '\n') {
            sentence[len] = 0;
            parse_sentence();
            len = 0;
        }
    }
    if (state.stamp.valid && HAL_GetTick() - state.stamp.timestamp_ms >= 3000U) {
        state.stamp.valid = 0U;
        SensorState_WriteGNSS(state);
    }
}
