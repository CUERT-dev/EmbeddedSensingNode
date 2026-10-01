#ifndef GPS_NEO6M_H
#define GPS_NEO6M_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float latitude;
    float longitude;
    bool has_fix;
    int satellites;
} GPS_Data;

/**
 * @brief Parses an NMEA GPS sentence into a GPS_Data struct.
 * @param sentence Raw NMEA text string received over UART.
 * @param out_data Pointer to GPS_Data struct to receive parsed fields.
 * @return true if sentence was valid GGA or RMC and parsed correctly, false otherwise.
 */
bool GPS_ParseNMEA(const char *sentence, GPS_Data *out_data);

#ifdef __cplusplus
}
#endif

#endif /* GPS_NEO6M_H */
