#ifndef GPS_NEO6M_H
#define GPS_NEO6M_H

#include <stdbool.h>

typedef struct
{
    float latitude;
    float longitude;
    bool has_fix;
    int satellites;
} GPS_Data;

/**
 * @brief Parse a GGA or RMC NMEA sentence.
 *
 * @param sentence Null-terminated NMEA sentence.
 * @param out_data Structure filled with the parsed GPS data.
 *
 * @return true if the sentence is supported and parsed correctly.
 * @return false for invalid pointers, malformed data,
 *         unsupported sentence types or an incorrect checksum.
 *
 * @note This function contains no UART or hardware calls.
 */
bool GPS_ParseNMEA(const char *sentence, GPS_Data *out_data);

#endif