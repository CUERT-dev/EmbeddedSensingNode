#include "gnss_app.h"
#include "FreeRTOS.h"
#include "gnss_parser.h"
#include "main.h"
#include "sensor_state.h"
#include "task.h"
#include "usart.h"
#include <string.h>

#define GNSS_BAUD_FAST 115200U
#define GNSS_BAUD_SLOW 9600U
#define GNSS_REPLY_MS 500U
#define GNSS_REPLY_MAX 128U
#define GNSS_BOOT_MS 2000U
#define GNSS_SENTENCE_MAX 160U
#define GNSS_STALE_MS 500U

#define GNSS_KALMAN_Q 0.05f
#define GNSS_KALMAN_R_BASE 0.40f
#define GNSS_KALMAN_R_MIN 0.25f
#define GNSS_SPEED_DEADBAND_MPS 0.35f
#define GNSS_SPEED_MAX_MPS 50.0f
#define GNSS_HDOP_MAX 5.0f
#define GNSS_MIN_SATS 4
#define GNSS_DT_MAX_MS 1000U

static GNSSParser_Data_t gnss_data;
static uint8_t dma_buf[2048], sentence[160], probe[GNSS_SENTENCE_MAX];
static uint16_t read_pos, len;
static TaskHandle_t gnss_task;
static volatile uint8_t rx_error;
static SensorStamp arrival;
static volatile uint32_t idle_ms, idle_cycles;
static uint8_t ready;
static GNSS_State state;
static char gnss_reply[GNSS_REPLY_MAX];
static uint32_t gnss_baud = GNSS_BAUD_SLOW;

static float kalman_x = 0.0f;
static float kalman_p = 1.0f;
static uint8_t stop_count = 0U;
static float prev_speed_mps = 0.0f;
static uint32_t prev_fix_ms = 0U;
static uint8_t has_prev_fix = 0U;

static double decimal_degrees(double nmea, uint8_t hemisphere)
{
    int degrees = (int)(nmea / 100.0);
    double value = degrees + (nmea - degrees * 100.0) / 60.0;
    return (hemisphere == 'S' || hemisphere == 'W') ? -value : value;
}

static void gnss_report(const char *text)
{
    (void)HAL_UART_Transmit(&hcom_uart[COM1], (const uint8_t *)text, (uint16_t)strlen(text), 100U);
}

static int32_t gnss_set_baud(uint32_t baud)
{
    if (huart1.Init.BaudRate == baud) {
        gnss_baud = baud;
        return 0;
    }
    (void)HAL_UART_AbortReceive(&huart1);
    huart1.Init.BaudRate = baud;
    if (HAL_UART_Init(&huart1) != HAL_OK) {
        return -1;
    }
    gnss_baud = baud;
    return 0;
}

static int32_t gnss_expect(const char *line, const char *expect)
{
    uint32_t used = 0U;
    uint32_t start;
    gnss_reply[0] = '\0';
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    if (HAL_UART_Transmit(&huart1, (const uint8_t *)line, (uint16_t)strlen(line), 100U) != HAL_OK) {
        return -1;
    }
    start = HAL_GetTick();
    while ((HAL_GetTick() - start) < GNSS_REPLY_MS) {
        uint8_t byte = 0U;
        if (HAL_UART_Receive(&huart1, &byte, 1U, 20U) != HAL_OK) {
            __HAL_UART_CLEAR_OREFLAG(&huart1);
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        if (used < (GNSS_REPLY_MAX - 1U)) {
            gnss_reply[used++] = (char)byte;
            gnss_reply[used] = '\0';
        }
        if (byte == '\n') {
            if (strstr(gnss_reply, expect) != NULL) {
                return 0;
            }
            used = 0U;
            gnss_reply[0] = '\0';
        }
    }
    return -1;
}

static uint32_t gnss_detect_baud(void)
{
    static const uint32_t candidates[2] = {GNSS_BAUD_FAST, GNSS_BAUD_SLOW};
    uint32_t i;

    for (i = 0U; i < 2U; i++) {
        uint32_t attempt;
        if (gnss_set_baud(candidates[i]) != 0) {
            continue;
        }
        for (attempt = 0U; attempt < 2U; attempt++) {
            if (gnss_expect("$PSTMGETPAR,1303*22\r\n", "$PSTMSETPAR,1303,") == 0) {
                return candidates[i];
            }
        }
    }
    return 0U;
}

static uint8_t gnss_wait_nmea(void)
{
    uint32_t start = HAL_GetTick();
    uint32_t used = 0U;
    uint8_t in_sentence = 0U;

    while ((HAL_GetTick() - start) < GNSS_BOOT_MS) {
        uint8_t byte = 0U;
        if (HAL_UART_Receive(&huart1, &byte, 1U, 20U) != HAL_OK) {
            __HAL_UART_CLEAR_OREFLAG(&huart1);
            continue;
        }
        if (byte == '$') {
            used = 0U;
            in_sentence = 1U;
        } else if (in_sentence == 0U) {
            continue;
        }
        if (used >= (GNSS_SENTENCE_MAX - 1U)) {
            in_sentence = 0U;
            continue;
        }
        probe[used++] = byte;
        if (byte == '\n') {
            if (used >= 7U && probe[1] == 'G' && probe[used - 2U] == '\r' &&
                GNSS_PARSER_CheckSanity(probe, used) == GNSS_PARSER_OK) {
                return 1U;
            }
            in_sentence = 0U;
            used = 0U;
        }
    }
    return 0U;
}

static int32_t gnss_provision(void)
{
    uint8_t rate_ok;
    uint8_t changed = 0U;
    uint32_t baud;

    baud = gnss_detect_baud();
    if (baud == 0U) {
        return -1;
    }
    rate_ok = (strstr(gnss_reply, "1.000000e-01") != NULL) ? 1U : 0U;
    if (baud != GNSS_BAUD_FAST) {
        if (gnss_expect("$PSTMSETPAR,1102,0xA*10\r\n", "$PSTMSETPAROK") != 0) {
            return -1;
        }
        changed = 1U;
    }
    if (gnss_expect("$PSTMSETPAR,1130,00,0*04\r\n", "$PSTMSETPAROK") != 0) {
        if (gnss_set_baud(GNSS_BAUD_FAST) != 0 ||
            gnss_expect("$PSTMSETPAR,1130,00,0*04\r\n", "$PSTMSETPAROK") != 0) {
            return -1;
        }
    }
    if (gnss_expect("$PSTMSETPAR,1303,0.1,0*29\r\n", "$PSTMSETPAROK") != 0) {
        return -1;
    }
    if (gnss_expect("$PSTMCFGMSGL,0,1,00000042,00000000*4A\r\n", "$PSTMCFGMSGLOK") != 0) {
        return -1;
    }
    if (rate_ok == 0U) {
        changed = 1U;
    }
    if (changed == 0U) {
        return 0;
    }
    if (gnss_expect("$PSTMSAVEPAR*58\r\n", "$PSTMSAVEPAROK") != 0) {
        return -1;
    }
    if (HAL_UART_Transmit(&huart1, (const uint8_t *)"$PSTMSRR*49\r\n", 13U, 100U) != HAL_OK) {
        return -1;
    }
    vTaskDelay(pdMS_TO_TICKS(2000));
    if (gnss_set_baud(GNSS_BAUD_FAST) != 0) {
        return -1;
    }
    if (gnss_wait_nmea() == 0U) {
        return -1;
    }
    return (gnss_expect("$PSTMGETPAR,1303*22\r\n", "1303,1.000000e-01") == 0) ? 0 : -1;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    (void)size;
    if (huart->Instance != USART1 || gnss_task == NULL)
        return;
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
    if (gnss_provision() != 0) {
        (void)gnss_set_baud(gnss_baud);
        gnss_report("GNSS: 10 Hz setup failed, check the shield\r\n");
    } else {
        gnss_report("GNSS: 10 Hz, 115200 baud\r\n");
    }
    ready = GNSS_PARSER_Init(&gnss_data) == GNSS_PARSER_OK;
    if (ready)
        ready = HAL_UARTEx_ReceiveToIdle_DMA(&huart1, dma_buf, sizeof dma_buf) == HAL_OK;
}
static float gnss_filter_speed(float raw_speed)
{
    float r_meas;
    float k_gain;

    if (raw_speed < 0.0f || raw_speed > GNSS_SPEED_MAX_MPS || state.satellites < GNSS_MIN_SATS ||
        state.hdop <= 0.0f || state.hdop > GNSS_HDOP_MAX) {
        return (kalman_x < GNSS_SPEED_DEADBAND_MPS) ? 0.0f : kalman_x;
    }

    if (raw_speed < GNSS_SPEED_DEADBAND_MPS) {
        if (stop_count < 2U) {
            stop_count++;
        }
        if (stop_count >= 2U) {
            kalman_x = 0.0f;
            return 0.0f;
        }
    } else {
        stop_count = 0U;
    }

    r_meas = GNSS_KALMAN_R_BASE * state.hdop;
    if (r_meas < GNSS_KALMAN_R_MIN) {
        r_meas = GNSS_KALMAN_R_MIN;
    }

    kalman_p += GNSS_KALMAN_Q;
    k_gain = kalman_p / (kalman_p + r_meas);
    kalman_x += k_gain * (raw_speed - kalman_x);
    kalman_p *= (1.0f - k_gain);

    return (kalman_x < GNSS_SPEED_DEADBAND_MPS) ? 0.0f : kalman_x;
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
                if (!state.fix_quality && state.stamp.valid != 0U) {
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
                state.utc = (uint32_t)rmc->utc.hh * 3600U + (uint32_t)rmc->utc.mm * 60U +
                            (uint32_t)rmc->utc.ss;
                if (state.stamp.valid) {
                    float raw_speed = rmc->speed * 0.514444f;
                    state.latitude_deg = decimal_degrees(rmc->xyz.lat, rmc->xyz.ns);
                    state.longitude_deg = decimal_degrees(rmc->xyz.lon, rmc->xyz.ew);
                    state.speed_mps = gnss_filter_speed(raw_speed);
                    if (has_prev_fix != 0U) {
                        uint32_t dt_ms = state.stamp.timestamp_ms - prev_fix_ms;
                        if (dt_ms > 0U && dt_ms <= GNSS_DT_MAX_MS) {
                            state.distance_m +=
                                0.5f * (prev_speed_mps + state.speed_mps) * ((float)dt_ms * 0.001f);
                        }
                    }
                    prev_speed_mps = state.speed_mps;
                    prev_fix_ms = state.stamp.timestamp_ms;
                    has_prev_fix = 1U;
                    state.course_deg = rmc->trackgood;
                } else {
                    has_prev_fix = 0U;
                    prev_speed_mps = 0.0f;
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
        vTaskDelay(pdMS_TO_TICKS(50));
        return;
    }
    uint16_t end =
        (uint16_t)((sizeof dma_buf - __HAL_DMA_GET_COUNTER(huart1.hdmarx)) % sizeof dma_buf);
    while (read_pos != end) {
        uint8_t b = dma_buf[read_pos];
        read_pos = (uint16_t)((read_pos + 1U) % sizeof dma_buf);
        if (b == '$') {
            len = 0;
            arrival = (SensorStamp){.timestamp_ms = idle_ms, .cycles = idle_cycles};
        } else if (len == 0U)
            continue;
        if (len >= sizeof sentence - 1U) {
            len = 0;
            continue;
        }
        sentence[len++] = b;
        if (b == '\n') {
            sentence[len] = 0;

            parse_sentence();
            len = 0;
        }
    }
    if (state.stamp.valid && HAL_GetTick() - state.stamp.timestamp_ms >= GNSS_STALE_MS) {
        state.stamp.valid = 0U;
        SensorState_WriteGNSS(state);
    }
}
