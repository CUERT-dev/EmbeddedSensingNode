/*
 * API_GPS.h
 *
 *  Created on: Nov 28, 2025
 *      Author: miro, Yousef Khaled, Salah Waheed, Tawfik ,Rodaina Ahmed, Amr Ismai, Bassel Shrief
 */

#ifndef API_GPS_H_
#define API_GPS_H_

#include "main.h"
#include <stdio.h>
#include <stdint.h>      	// Fixed-width types
#include <stdbool.h>     	// bool type
#include "math.h"
#include "string.h"
#include "lwgps/lwgps.h"
#include "uartRingBuffer.h"
#include "API_GPS_CFG.h"
#include "kalman_filter.h"
#include "UART_PRINT.h"


/* ================= CONSTANTS ================= */
#define SPEED_KMH_2_MS_CONSTANT (5.0/18.0 f)

// --- SYSTEM CONFIGURATION ---
// Change this to 1, 5, or 10 to match your Neo-7M hardware configuration
#define SYSTEM_GPS_HZ 1

// Automatically calculates the millisecond window (with a 10ms tolerance for UART jitter)
#define GPS_PROCESS_PERIOD_MS ((1000 / SYSTEM_GPS_HZ) - 10)

/* External Handles */
extern UART_HandleTypeDef huart1;
#define SERIAL_HANDLER	huart1


extern const float StartLine_lat[2];
extern const float StartLine_long[2];
extern const float total_Track_distance;
/* ================= GPS STATE ================= */

/* Fix Flags */
extern bool gps_hasFix;
extern bool gps_validLocation;
extern bool gps_validTime;
extern bool gps_validSats;

/* Speed (km/h) */
extern float gps_speed_kmh;

/* Position (decimal degrees) */
extern float gps_lat;
extern float gps_lon;

/* Time (UTC) */
extern uint8_t gps_hours;
extern uint8_t gps_minutes;
extern uint8_t gps_seconds;

/* Satellites */
extern uint8_t gps_sats;

/* Lap info */
extern uint16_t gps_currentLap;
extern float gps_lapDistance_km;
extern float gps_totalDistance_km;


/* ================= PUBLIC API ================= */
/* Initialize GPS module + parser */
void API_GPS_Init(void);

/* Periodic update (call every GPS_UPDATE_RATE_MS) */
void API_GPS_Update(uint8_t *raw_buffer, uint16_t len);

/* Lap calculation */
void API_GPS_Laps_Counter(void);

#endif
