#include "uart_relay.h"
#include <string.h>

#define FRAME_SIZE  (3 + sizeof(TelemetryPacket))   /* start + len + payload + checksum */

void UART_Init(void)
{
	/*You can also change of any parameters here like the parity and stop bits*/
    RELAY_SERIAL.setRxBufferSize(RELAY_RX_BUF_SIZE);   // must be called before begin()
    RELAY_SERIAL.begin(RELAY_BAUD, SERIAL_8N1, RELAY_RX_PIN, RELAY_TX_PIN);  // 8 data bits, no parity, 1 stop bit
}

bool UART_ReceiveTelemetryPacket(TelemetryPacket *out_packet)
{
    uint8_t frame[FRAME_SIZE];  //array with the frame size to store the received data
    size_t n = 0;   //a counter that holds how many bytes are currently waiting in the UART receive buffer

    n = RELAY_SERIAL.available(); // function that returns the number of bytes in the buffer currently
    if (n < FRAME_SIZE) return false;  // if the number of bytes is less than frame size so it is not complete data so return false

    RELAY_SERIAL.readBytes(frame, 1); //function that returns the first byte
    if (frame[0] != FRAME_START_BYTE) return false; // if the first byte is not our start byte so return false

    RELAY_SERIAL.readBytes(frame + 1, FRAME_SIZE - 1); // Reads the rest of the frame
    if (frame[1] != sizeof(TelemetryPacket)) return false; // check if the message length is the same as our struct length if not it returns false

    uint8_t chk = 0;
    for (size_t i = 0; i < sizeof(TelemetryPacket); i++) chk ^= frame[2 + i];
    if (chk != frame[FRAME_SIZE - 1]) return false;  // making the check sum and if they are not identical it returns false

    memcpy(out_packet, &frame[2], sizeof(TelemetryPacket)); //after checking that everything is ok we use this function to put the data in the given struct
    return true;
}