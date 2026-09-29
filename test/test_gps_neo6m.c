#include "unity.h"
#include "gps_neo6m.h"
#include <string.h>



/**
 * @brief UT-001: Test normal parsing of a valid GPS GGA NMEA sentence.
 * Verifies that fields are written by reference into the GPS_Data struct.
 */
void test_GPS_ParseNMEA_ValidGGA_FillsStructCorrectly(void) {
    /* Standard Cairo University location sample NMEA sentence */
    const char *sentence = "$GPGGA,123519,3001.6200,N,03112.4800,E,1,08,0.9,545.4,M,46.9,M,,*47";
    GPS_Data result = {0};

    bool status = GPS_ParseNMEA(sentence, &result);

    TEST_ASSERT_TRUE_MESSAGE(status, "GPS_ParseNMEA should return true for valid GGA sentence");
    TEST_ASSERT_TRUE_MESSAGE(result.has_fix, "GPS_Data has_fix should be true");
    TEST_ASSERT_EQUAL_INT_MESSAGE(8, result.satellites, "Satellite count mismatch");

    /* 30 deg 01.6200 min N -> 30 + 1.62/60 = 30.0270 */
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.001f, 30.0270f, result.latitude, "Latitude conversion mismatch");
    /* 31 deg 12.4800 min E -> 31 + 12.48/60 = 31.2080 */
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.001f, 31.2080f, result.longitude, "Longitude conversion mismatch");
}

/**
 * @brief UT-002: Test rejection of garbled / invalid NMEA sentence.
 * Asserts function returns false and protects output struct.
 */
void test_GPS_ParseNMEA_GarbledSentence_ReturnsFalse(void) {
    const char *garbled_sentence = "$GPGGA,INVALID_FIELD_DATA*FF";
    GPS_Data result = { .has_fix = true, .latitude = 99.0f };

    bool status = GPS_ParseNMEA(garbled_sentence, &result);

    TEST_ASSERT_FALSE_MESSAGE(status, "GPS_ParseNMEA should return false for garbled sentence");
    TEST_ASSERT_FALSE_MESSAGE(result.has_fix, "GPS_Data has_fix should be false on failure");
}

/**
 * @brief Test graceful handling of NULL pointer input.
 */
void test_GPS_ParseNMEA_NullPointer_HandlesGracefully(void) {
    GPS_Data result;
    TEST_ASSERT_FALSE(GPS_ParseNMEA(NULL, &result));
    TEST_ASSERT_FALSE(GPS_ParseNMEA("$GPGGA,...", NULL));
}
