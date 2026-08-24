/*
 * API_GPS_cfg.h
 *
 *  Created on: Nov 28, 2025
 *      Author: miro, Yousef Khaled, Salah Waheed, Tawfik ,Rodaina Ahmed, Amr Ismai, Bassel Shrief
 */

#ifndef API_GPS_CFG_H
#define API_GPS_CFG_H

	/* ================== MODES ================== */
	#define WALKING_MODE   0
	#define CAR_MODE       1
	#define RAW_SPEED      0
	#define KALM_SPEED     1

	/* ================== LAP MODES ================== */
	#define HANDSA_LAP     0 //  infront of Cuert Workshop (mechnical work shop is the loop)`
	#define QATAR_LAP      1
	#define TAGM3_LAP      2

	#define BIG_TRACK      0

	/* ================== SYSTEM CONFIG ================== */
	#define GPS_UPDATE_RATE_MS     200
	//#define GPS_BAUD_RATE      38400
	// Enable (1) or Disable (0) the DWT microsecond profiler
	#define PROFILE_PIPELINE 1
	#if PROFILE_PIPELINE == 1
    // ARM Cortex-M3 DWT Hardware Registers
    #define DWT_CTRL    (*(volatile uint32_t *)0xE0001000)
    #define DWT_CYCCNT  (*(volatile uint32_t *)0xE0001004)
    #define DEMCR       (*(volatile uint32_t *)0xE000EDFC)
	#endif
	#define GPS_DEBUG              0 		// 1 debug else no serial
	#define LAP_DEBUG              0 		// 1 Lap flags else no print
	#define GPS_MODE               CAR_MODE //CAR_MODE - WALKING_MODE
	#define NO_FIX_NUM             1		//To print no fix num time


	// ===================== GPS SPEED THRESHOLDS =====================
	#define STATIONARY_ENTER_KMH  (0.55f)   // Below this → start stationary timer
	#define STATIONARY_EXIT_KMH   (1.40f)   // Above this → exit stationary state
	#define SPEED_MODE            KALM_SPEED
	#define SPEED_DECAY_RATIO     (0.75f)
	#define MIN_SPEED             (0.45f)
	#define STATIONARY_TIME_MS     (3000)
	#define MIN_SAT               (4)

	// ===================== GPS DISTANCE THRESHOLDS =====================
	#define HAVERSINE_TRUST           (0.75f)   // Below this → start stationary timer
	#define INSTENTANOUS_SPEED_TRUST  (0.25f)   // Above this → exit stationary state
	#define WALK_MAX_KMH              (7.0f)
	#define WALK_MIN_KMH              (2.2f)
	//#define RUN_MAX_KMH             (15.0f)


	// ================= LAP DETECTION =================
	#define LAP_MODE              HANDSA_LAP
	#define LAP_COOLDOWN_MS       5000  // minimum time to count a lap
	#define START_ARM_RATIO       0.5f  // minimum distance to begin the first lap
	#define DIR_DOT_THRESHOLD     0.25f  // minimum angle of the resulting vector from the 2 points
	#define MIN_LAP_PROGRESS_RATIO 0.5f

	// ==================== Track Configurations ==================

	//Starting Line:
	  #if LAP_MODE == QATAR_LAP
		  //Point 1:
		  #define LONG1  (51.45222222f)
		  #define LAT1    (25.4875f)
		  //Point 2:
		  #define LONG2   (51.45f)
		  #define LAT2    (25.48638889f)

		  // Track config (replace with real coordinates)
		  #define TOTAL_TRACK_DISTANCE_KM   3.676f
		  #define TRACK_TYPE BIG_TRACK
		  #define LAP_RADIUS_M          7.0f  // minimum distance from starting line

	  #elif LAP_MODE == HANDSA_LAP
		  //Point 1:
		  #define LONG1 (31.212270f)
		  #define LAT1  (30.025522f)
		  //Point 2:
		  #define LONG2 (31.212397f)
		  #define LAT2  (30.024321f)

		  // Track config (replace with real coordinates)
		  #define TOTAL_TRACK_DISTANCE_KM   (0.2f)
		  #define TRACK_TYPE BIG_TRACK
		  #define LAP_RADIUS_M          2.0f  // minimum distance from starting line

	  #elif LAP_MODE == TAGM3_LAP
		  //Point 1:
		  #define LONG1 (31.211414f)
		  #define LAT1  (30.026560f)
		  //Point 2:
		  #define LONG2 (31.209678f)
		  #define LAT2  (30.027046f)

		  // Track config (replace with real coordinates)
		  #define TOTAL_TRACK_DISTANCE_KM   (0.13f)
		  #define TRACK_TYPE BIG_TRACK
		  #define LAP_RADIUS_M          5.0f  // minimum distance from starting line
	  #endif

	// ==================== Filtering Configurations ==================
	#if GPS_MODE == WALKING_MODE

		#define	MIN_STEP_KM  	(0.0007f)   // 1 meter (best for walking)
		#define MAX_STEP_KM    	(0.05f)    // 50 meters max (walking doesn't jump more than this)

	#elif GPS_MODE == CAR_MODE

		#define MIN_STEP_KM  	(0.0007f)   // ignore <1m drift
		#define	MAX_STEP_KM  	(0.012f)    // ignore >120m spikes

	#endif

	// =========================================================
	//                     INTERNAL STRUCT
	// =========================================================
	typedef struct {
		float gps_totalDistance_km;
		float gps_lapDistance_km;
		uint16_t gps_currentLap;
	}LapData_t;


#endif // API_GPS_CFG_H
