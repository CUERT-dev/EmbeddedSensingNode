#ifndef UART_RELAY_H
#define UART_RELAY_H

#include <stdbool.h>
#include "driver/uart.h"          /* for UART_NUM_2 */
#include "telemetry_packet.h"     /* TelemetryPacket defined by Farah*/

/* Frame: [START][LEN][TelemetryPacket bytes][XOR checksum of payload] */

/* ---- Frame settings ---- */
#ifndef FRAME_START_BYTE
#define FRAME_START_BYTE   0xAA
#endif


/* ---- UART settings ---- */
/*You can change any of this parameters of UART frame*/
#ifndef RELAY_UART_PORT
#define RELAY_UART_PORT    UART_NUM_2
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
