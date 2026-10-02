#ifndef UART_RELAY_H
#define UART_RELAY_H

#include <Arduino.h>
#include <stdbool.h>


typedef struct {
    float accel_x, accel_y, accel_z;
    float gyro_x, gyro_y, gyro_z;
    float latitude;
    float longitude;
    bool has_fix;
    uint32_t timestamp_ms;
} TelemetryPacket;    /* TelemetryPacket that will be returned at the end of the function*/

/* Frame: [START][LEN][TelemetryPacket bytes][XOR checksum of payload] */

/* ---- Frame settings ---- */
#ifndef FRAME_START_BYTE
#define FRAME_START_BYTE   0xAA
#endif


/* ---- UART settings ---- */
/*You can change any of this parameters of UART frame*/
#ifndef RELAY_SERIAL
#define RELAY_SERIAL       Serial2      /* UART2 on the ESP32 */
#endif
#ifndef RELAY_BAUD
#define RELAY_BAUD         115200
#endif
#ifndef RELAY_TX_PIN
#define RELAY_TX_PIN       17
#endif
#ifndef RELAY_RX_PIN
#define RELAY_RX_PIN       16
#endif
#ifndef RELAY_RX_BUF_SIZE
#define RELAY_RX_BUF_SIZE  256
#endif

/*The function you should call in setup to be ready to use The UART by the parameters you already set*/
void UART_Init(void);

/*function that returns bool by true or false as it received the /
 * data succ. or not and fill the struct that you will pass with reference*/
bool UART_ReceiveTelemetryPacket(TelemetryPacket *out_packet);

#endif