#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include "unity.h"

/* Forward declare all test functions */
/* 1. GPS Tests */
extern void test_GPS_ParseNMEA_ValidGGA_FillsStructCorrectly(void);
extern void test_GPS_ParseNMEA_GarbledSentence_ReturnsFalse(void);
extern void test_GPS_ParseNMEA_NullPointer_HandlesGracefully(void);

/* 2. IMU Filter Tests */
extern void test_IMU_FilterData_NormalAveraging_CalculatesAccurateMeans(void);
extern void test_IMU_FilterData_EmptyOrZeroSamples_HandlesGracefully(void);
extern void test_IMU_FilterData_SingleSample_PassesThrough(void);

/* 3. BMI160 Tests */
extern void test_BMI160_ReadData_ValidChipId_ReturnsOkAndPopulatesStruct(void);
extern void test_BMI160_ReadData_InvalidChipId_ReturnsError(void);
extern void test_BMI160_ReadData_BusFailure_ReturnsError(void);
extern void test_BMI160_ReadData_NullPointer_ReturnsError(void);

/* 4. UART Relay Tests */
extern void test_UART_Receive_ValidFrame_ExtractsPacketAndMatchesChecksum(void);
extern void test_UART_Receive_CorruptedChecksum_RejectsFrameAndLeavesPacketUntouched(void);
extern void test_UART_Receive_MissingStartByte_RejectsFrame(void);

/* 5. MQTT Publish Tests */
extern void test_MQTT_Publish_ConnectedBroker_SerializesJsonAndSucceeds(void);
extern void test_MQTT_Publish_DisconnectedBroker_ReturnsFalse(void);
extern void test_MQTT_Publish_NullPointer_ReturnsFalse(void);

/* 6. Integration Tests */
extern void test_Integration_STM32_ReadsSensorsAndPacksTelemetryPacket(void);
extern void test_Integration_ESP32_RelaysPacketFromUARTToMQTT(void);
extern void test_Integration_ESP32_IdleLoop_ReturnsOkWithoutPublish(void);

void Mock_BMI160_Reset(void);
void Mock_UART_Reset(void);
void Mock_MQTT_Reset(void);

void setUp(void) {
    Mock_BMI160_Reset();
    Mock_UART_Reset();
    Mock_MQTT_Reset();
}

void tearDown(void) {
}

int main(void) {
    UNITY_BEGIN();

    printf("\n=======================================================\n");
    printf("   CUERT Sensing Node - Automated Test Suite (Unity)\n");
    printf("   Validation Lead: Abdelwadoud\n");
    printf("=======================================================\n\n");

    /* Group 1: GPS Parser (Rodaina) */
    printf("--- [UT-001, UT-002] Rodaina: GPS NMEA Parser ---\n");
    RUN_TEST(test_GPS_ParseNMEA_ValidGGA_FillsStructCorrectly);
    RUN_TEST(test_GPS_ParseNMEA_GarbledSentence_ReturnsFalse);
    RUN_TEST(test_GPS_ParseNMEA_NullPointer_HandlesGracefully);

    /* Group 2: IMU Filter (Rabe3) */
    printf("\n--- [UT-003, UT-004] Rabe3: IMU Filter Moving Average ---\n");
    RUN_TEST(test_IMU_FilterData_NormalAveraging_CalculatesAccurateMeans);
    RUN_TEST(test_IMU_FilterData_EmptyOrZeroSamples_HandlesGracefully);
    RUN_TEST(test_IMU_FilterData_SingleSample_PassesThrough);

    /* Group 3: BMI160 Sensor (Boody) */
    printf("\n--- [UT-005] Boody: BMI160 Driver & Register Read (Mock I2C) ---\n");
    RUN_TEST(test_BMI160_ReadData_ValidChipId_ReturnsOkAndPopulatesStruct);
    RUN_TEST(test_BMI160_ReadData_InvalidChipId_ReturnsError);
    RUN_TEST(test_BMI160_ReadData_BusFailure_ReturnsError);
    RUN_TEST(test_BMI160_ReadData_NullPointer_ReturnsError);

    /* Group 4: UART Relay Receive (Boda) */
    printf("\n--- [UT-006] Boda: UART Packet Reception & XOR Checksum ---\n");
    RUN_TEST(test_UART_Receive_ValidFrame_ExtractsPacketAndMatchesChecksum);
    RUN_TEST(test_UART_Receive_CorruptedChecksum_RejectsFrameAndLeavesPacketUntouched);
    RUN_TEST(test_UART_Receive_MissingStartByte_RejectsFrame);

    /* Group 5: MQTT Publish (Ahmed) */
    printf("\n--- [UT-007] Ahmed: MQTT Telemetry Publish & JSON Serialization ---\n");
    RUN_TEST(test_MQTT_Publish_ConnectedBroker_SerializesJsonAndSucceeds);
    RUN_TEST(test_MQTT_Publish_DisconnectedBroker_ReturnsFalse);
    RUN_TEST(test_MQTT_Publish_NullPointer_ReturnsFalse);

    /* Group 6: Maintainer Integration (Farah & Ali) */
    printf("\n--- [UT-008] Maintainer Integration (Farah & Ali) ---\n");
    RUN_TEST(test_Integration_STM32_ReadsSensorsAndPacksTelemetryPacket);
    RUN_TEST(test_Integration_ESP32_RelaysPacketFromUARTToMQTT);
    RUN_TEST(test_Integration_ESP32_IdleLoop_ReturnsOkWithoutPublish);

    printf("\n=======================================================\n");
    return UNITY_END();
}
