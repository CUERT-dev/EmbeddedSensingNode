#include "unity.h"
#include "uart_relay.h"
#include <string.h>



/**
 * @brief Helper to construct a valid UART packet frame:
 * [0xAA] [length] [payload bytes...] [XOR checksum]
 */
static void build_uart_frame(const TelemetryPacket *packet, uint8_t *out_frame, size_t *out_len, bool corrupt_checksum) {
    out_frame[0] = UART_FRAME_START_BYTE;
    out_frame[1] = (uint8_t)sizeof(TelemetryPacket);
    memcpy(&out_frame[2], packet, sizeof(TelemetryPacket));

    uint8_t checksum = 0;
    const uint8_t *payload_bytes = (const uint8_t*)packet;
    for (size_t i = 0; i < sizeof(TelemetryPacket); i++) {
        checksum ^= payload_bytes[i];
    }

    if (corrupt_checksum) {
        checksum ^= 0xFF; /* Deliberately flip all bits */
    }

    out_frame[2 + sizeof(TelemetryPacket)] = checksum;
    *out_len = 1 + 1 + sizeof(TelemetryPacket) + 1;
}

/**
 * @brief UT-006 (Part 1): Test UART reception of a valid frame.
 * Checks start byte 0xAA, payload length, XOR checksum match, and extracts packet by reference.
 */
void test_UART_Receive_ValidFrame_ExtractsPacketAndMatchesChecksum(void) {
    TelemetryPacket expected = {
        .accel_x = 0.12f, .accel_y = 0.34f, .accel_z = 0.98f,
        .gyro_x = 5.0f,   .gyro_y = -3.0f,  .gyro_z = 1.0f,
        .latitude = 30.027f, .longitude = 31.208f,
        .has_fix = true, .timestamp_ms = 45000
    };

    uint8_t frame_buffer[256];
    size_t frame_len = 0;
    build_uart_frame(&expected, frame_buffer, &frame_len, false);

    Mock_UART_InjectByteStream(frame_buffer, frame_len);

    TelemetryPacket received = {0};
    bool success = UART_ReceiveTelemetryPacket(&received);

    TEST_ASSERT_TRUE_MESSAGE(success, "UART_ReceiveTelemetryPacket should succeed for a valid frame");
    TEST_ASSERT_EQUAL_FLOAT(expected.accel_x, received.accel_x);
    TEST_ASSERT_EQUAL_FLOAT(expected.accel_y, received.accel_y);
    TEST_ASSERT_EQUAL_FLOAT(expected.accel_z, received.accel_z);
    TEST_ASSERT_EQUAL_FLOAT(expected.gyro_x, received.gyro_x);
    TEST_ASSERT_EQUAL_FLOAT(expected.latitude, received.latitude);
    TEST_ASSERT_EQUAL_FLOAT(expected.longitude, received.longitude);
    TEST_ASSERT_TRUE(received.has_fix);
    TEST_ASSERT_EQUAL_UINT32(expected.timestamp_ms, received.timestamp_ms);
}

/**
 * @brief UT-006 (Part 2): Test rejection of a corrupted frame (invalid checksum).
 * Asserts returns false and leaves out_packet untouched.
 */
void test_UART_Receive_CorruptedChecksum_RejectsFrameAndLeavesPacketUntouched(void) {
    TelemetryPacket sample = {
        .accel_x = 1.0f, .accel_y = 2.0f, .accel_z = 3.0f,
        .latitude = 30.0f, .longitude = 31.0f, .has_fix = true, .timestamp_ms = 123
    };

    uint8_t frame_buffer[256];
    size_t frame_len = 0;
    build_uart_frame(&sample, frame_buffer, &frame_len, true /* Corrupt checksum */);

    Mock_UART_InjectByteStream(frame_buffer, frame_len);

    TelemetryPacket received = { .timestamp_ms = 9999 };
    bool success = UART_ReceiveTelemetryPacket(&received);

    TEST_ASSERT_FALSE_MESSAGE(success, "UART_ReceiveTelemetryPacket should reject corrupted checksum");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(9999, received.timestamp_ms, "out_packet should remain untouched on failure");
}

/**
 * @brief Test rejection when start byte 0xAA is missing.
 */
void test_UART_Receive_MissingStartByte_RejectsFrame(void) {
    uint8_t junk[10] = {0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99};
    Mock_UART_InjectByteStream(junk, sizeof(junk));

    TelemetryPacket received;
    TEST_ASSERT_FALSE(UART_ReceiveTelemetryPacket(&received));
}
