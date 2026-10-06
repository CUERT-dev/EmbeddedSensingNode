#ifndef UART_RELAY_H
#define UART_RELAY_H

#include "telemetry.h"

#ifdef __cplusplus
extern "C" {
#endif

#define UART_FRAME_START_BYTE 0xAA

/**
 * @brief Receives TelemetryPacket over UART frame: [0xAA] [Length] [Payload...] [XOR Checksum].
 * @param out_packet Pointer to TelemetryPacket struct filled by reference.
 * @return true if complete valid frame arrived and checksum matched, false otherwise.
 */
bool UART_ReceiveTelemetryPacket(TelemetryPacket *out_packet);

/* Testing / Mock Helper Functions */
void Mock_UART_InjectByteStream(const uint8_t *data, size_t length);
void Mock_UART_Reset(void);

#ifdef __cplusplus
}
#endif

#endif /* UART_RELAY_H */
