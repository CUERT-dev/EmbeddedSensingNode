#include "gps_neo6m.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define GPS_MAX_SENTENCE_LENGTH 128U
#define GPS_MAX_FIELDS          20U

/*
 * Private function declarations.
 * These functions can only be used inside this source file.
 */
static bool GPS_ValidateChecksum(const char *sentence);

static size_t GPS_SplitFields(char *text,
                              char *fields[],
                              size_t maximum_fields);

static bool GPS_ParseGGA(char *fields[],
                         size_t field_count,
                         GPS_Data *result);

static bool GPS_ParseRMC(char *fields[],
                         size_t field_count,
                         GPS_Data *result);

static bool GPS_ConvertCoordinate(const char *coordinate,
                                  char direction,
                                  bool is_latitude,
                                  float *result);


/*
 * Public parser function.
 */
bool GPS_ParseNMEA(const char *sentence, GPS_Data *out_data)
{
    char buffer[GPS_MAX_SENTENCE_LENGTH];
    char *fields[GPS_MAX_FIELDS];
    char *checksum_position;

    size_t sentence_length;
    size_t field_count;

    /*
     * Store results temporarily.
     *
     * out_data is changed only after parsing succeeds.
     */
    GPS_Data parsed_data = {0};

    if ((sentence == NULL) || (out_data == NULL))
    {
        return false;
    }

    sentence_length = strlen(sentence);

    if ((sentence_length == 0U) ||
        (sentence_length >= GPS_MAX_SENTENCE_LENGTH))
    {
        return false;
    }

    /*
     * Every NMEA sentence must begin with '$'.
     */
    if (sentence[0] != '$')
    {
        return false;
    }

    /*
     * Reject the sentence if its checksum is missing
     * or incorrect.
     */
    if (!GPS_ValidateChecksum(sentence))
    {
        return false;
    }

    /*
     * Copy the sentence because field splitting modifies it.
     * The caller's original sentence remains unchanged.
     */
    memcpy(buffer, sentence, sentence_length + 1U);

    /*
     * Remove the first '$' by moving the remaining text
     * one character to the left.
     */
    memmove(buffer, &buffer[1], sentence_length);

    /*
     * Find '*' and remove the checksum section.
     */
    checksum_position = strchr(buffer, '*');

    if (checksum_position == NULL)
    {
        return false;
    }

    *checksum_position = '\0';

    /*
     * Split the sentence wherever a comma appears.
     */
    field_count = GPS_SplitFields(buffer,
                                  fields,
                                  GPS_MAX_FIELDS);

    if (field_count == 0U)
    {
        return false;
    }

    /*
     * Support both:
     *
     * GP = GPS talker
     * GN = combined GNSS talker
     */
    if ((strcmp(fields[0], "GPGGA") == 0) ||
        (strcmp(fields[0], "GNGGA") == 0))
    {
        if (!GPS_ParseGGA(fields,
                          field_count,
                          &parsed_data))
        {
            return false;
        }
    }
    else if ((strcmp(fields[0], "GPRMC") == 0) ||
             (strcmp(fields[0], "GNRMC") == 0))
    {
        if (!GPS_ParseRMC(fields,
                          field_count,
                          &parsed_data))
        {
            return false;
        }
    }
    else
    {
        /*
         * The sentence may be valid NMEA, but this parser
         * only supports GGA and RMC.
         */
        return false;
    }

    /*
     * Copy the result into the caller's structure only
     * after successful parsing.
     */
    *out_data = parsed_data;

    return true;
}


/*
 * Parse a GGA sentence.
 */
static bool GPS_ParseGGA(char *fields[],
                         size_t field_count,
                         GPS_Data *result)
{
    char *conversion_end;
    long fix_quality;
    long satellites;

    /*
     * Important GGA fields:
     *
     * fields[0] = sentence type
     * fields[1] = UTC time
     * fields[2] = latitude
     * fields[3] = N or S
     * fields[4] = longitude
     * fields[5] = E or W
     * fields[6] = fix quality
     * fields[7] = number of satellites
     */
    if ((fields == NULL) ||
        (result == NULL) ||
        (field_count < 8U))
    {
        return false;
    }

    if ((fields[6][0] == '\0') ||
        (fields[7][0] == '\0'))
    {
        return false;
    }

    fix_quality = strtol(fields[6],
                         &conversion_end,
                         10);

    if ((conversion_end == fields[6]) ||
        (*conversion_end != '\0') ||
        (fix_quality < 0L))
    {
        return false;
    }

    satellites = strtol(fields[7],
                        &conversion_end,
                        10);

    if ((conversion_end == fields[7]) ||
        (*conversion_end != '\0') ||
        (satellites < 0L) ||
        (satellites > 100L))
    {
        return false;
    }

    result->has_fix = (fix_quality > 0L);
    result->satellites = (int)satellites;

    /*
     * Fix quality zero means the sentence is valid,
     * but the GPS does not currently have a position fix.
     */
    if (!result->has_fix)
    {
        result->latitude = 0.0f;
        result->longitude = 0.0f;

        return true;
    }

    /*
     * A valid fix must contain coordinates and directions.
     */
    if ((fields[2][0] == '\0') ||
        (fields[3][0] == '\0') ||
        (fields[4][0] == '\0') ||
        (fields[5][0] == '\0'))
    {
        return false;
    }

    if (!GPS_ConvertCoordinate(fields[2],
                               fields[3][0],
                               true,
                               &result->latitude))
    {
        return false;
    }

    if (!GPS_ConvertCoordinate(fields[4],
                               fields[5][0],
                               false,
                               &result->longitude))
    {
        return false;
    }

    return true;
}


/*
 * Parse an RMC sentence.
 */
static bool GPS_ParseRMC(char *fields[],
                         size_t field_count,
                         GPS_Data *result)
{
    /*
     * Important RMC fields:
     *
     * fields[0] = sentence type
     * fields[1] = UTC time
     * fields[2] = status: A is valid, V is invalid
     * fields[3] = latitude
     * fields[4] = N or S
     * fields[5] = longitude
     * fields[6] = E or W
     */
    if ((fields == NULL) ||
        (result == NULL) ||
        (field_count < 7U))
    {
        return false;
    }

    if (fields[2][0] == '\0')
    {
        return false;
    }

    if ((fields[2][0] != 'A') &&
        (fields[2][0] != 'V'))
    {
        return false;
    }

    result->has_fix = (fields[2][0] == 'A');

    /*
     * RMC does not contain the number of satellites.
     */
    result->satellites = 0;

    /*
     * Status V means the sentence was parsed,
     * but the position is currently invalid.
     */
    if (!result->has_fix)
    {
        result->latitude = 0.0f;
        result->longitude = 0.0f;

        return true;
    }

    if ((fields[3][0] == '\0') ||
        (fields[4][0] == '\0') ||
        (fields[5][0] == '\0') ||
        (fields[6][0] == '\0'))
    {
        return false;
    }

    if (!GPS_ConvertCoordinate(fields[3],
                               fields[4][0],
                               true,
                               &result->latitude))
    {
        return false;
    }

    if (!GPS_ConvertCoordinate(fields[5],
                               fields[6][0],
                               false,
                               &result->longitude))
    {
        return false;
    }

    return true;
}


/*
 * Convert NMEA coordinate format to decimal degrees.
 *
 * Latitude example:
 * 4807.038,N
 *
 * 48 degrees + 7.038 / 60 = 48.1173 degrees
 */
static bool GPS_ConvertCoordinate(const char *coordinate,
                                  char direction,
                                  bool is_latitude,
                                  float *result)
{
    char *conversion_end;

    float raw_coordinate;
    float minutes;
    float decimal_degrees;

    int degrees;

    if ((coordinate == NULL) ||
        (result == NULL) ||
        (coordinate[0] == '\0'))
    {
        return false;
    }

    /*
     * Latitude accepts only N or S.
     * Longitude accepts only E or W.
     */
    if (is_latitude)
    {
        if ((direction != 'N') && (direction != 'S'))
        {
            return false;
        }
    }
    else
    {
        if ((direction != 'E') && (direction != 'W'))
        {
            return false;
        }
    }

    raw_coordinate = strtof(coordinate,
                            &conversion_end);

    /*
     * strtof must successfully convert the entire field.
     */
    if ((conversion_end == coordinate) ||
        (*conversion_end != '\0'))
    {
        return false;
    }

    if (raw_coordinate < 0.0f)
    {
        return false;
    }

    /*
     * NMEA format is:
     *
     * ddmm.mmmm   for latitude
     * dddmm.mmmm  for longitude
     *
     * Dividing by 100 separates the degrees.
     */
    degrees = (int)(raw_coordinate / 100.0f);

    minutes =
        raw_coordinate - ((float)degrees * 100.0f);

    if ((minutes < 0.0f) || (minutes >= 60.0f))
    {
        return false;
    }

    decimal_degrees =
        (float)degrees + (minutes / 60.0f);

    if (is_latitude && (decimal_degrees > 90.0f))
    {
        return false;
    }

    if ((!is_latitude) && (decimal_degrees > 180.0f))
    {
        return false;
    }

    /*
     * South and West coordinates are negative.
     */
    if ((direction == 'S') || (direction == 'W'))
    {
        decimal_degrees = -decimal_degrees;
    }

    *result = decimal_degrees;

    return true;
}


/*
 * Split comma-separated fields.
 *
 * Each comma is replaced by '\0', turning every field
 * into a separate C string inside the same buffer.
 */
static size_t GPS_SplitFields(char *text,
                              char *fields[],
                              size_t maximum_fields)
{
    size_t field_count = 0U;
    char *current_character;

    if ((text == NULL) ||
        (fields == NULL) ||
        (maximum_fields == 0U))
    {
        return 0U;
    }

    current_character = text;

    fields[field_count++] = current_character;

    while (*current_character != '\0')
    {
        if (*current_character == ',')
        {
            *current_character = '\0';

            if (field_count >= maximum_fields)
            {
                return 0U;
            }

            fields[field_count++] =
                current_character + 1;
        }

        current_character++;
    }

    return field_count;
}


/*
 * Validate the XOR checksum at the end of an NMEA sentence.
 *
 * Example:
 * $GPGGA,...*47
 *
 * XOR every character between '$' and '*'.
 */
static bool GPS_ValidateChecksum(const char *sentence)
{
    const char *asterisk;
    const char *current_character;

    char checksum_text[3];
    char *conversion_end;

    unsigned long received_checksum;
    uint8_t calculated_checksum = 0U;

    if ((sentence == NULL) || (sentence[0] != '$'))
    {
        return false;
    }

    asterisk = strchr(sentence, '*');

    if (asterisk == NULL)
    {
        return false;
    }

    /*
     * Two hexadecimal characters must follow '*'.
     */
    if ((asterisk[1] == '\0') ||
        (asterisk[2] == '\0'))
    {
        return false;
    }

    checksum_text[0] = asterisk[1];
    checksum_text[1] = asterisk[2];
    checksum_text[2] = '\0';

    received_checksum =
        strtoul(checksum_text,
                &conversion_end,
                16);

    if ((conversion_end == checksum_text) ||
        (*conversion_end != '\0') ||
        (received_checksum > 0xFFUL))
    {
        return false;
    }

    /*
     * Begin after '$' and stop before '*'.
     */
    current_character = &sentence[1];

    while (current_character < asterisk)
    {
        calculated_checksum ^=
            (uint8_t)(*current_character);

        current_character++;
    }

    return calculated_checksum ==
           (uint8_t)received_checksum;
}