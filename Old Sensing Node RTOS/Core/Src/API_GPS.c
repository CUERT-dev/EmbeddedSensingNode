#include "API_GPS.h"


/* --- Private Variables (Ported from ESP32 Globals) --- */
lwgps_t hgps;
GPSKalman kfGPS;
KalmanFilter kfSpeed;

// --------------------- Global Flags -------------------------
/* --- Global Physical Footprints (Actual Memory Allocation) --- */
const float StartLine_lat[2]  = { LAT1, LAT2 };
const float StartLine_long[2] = { LONG1, LONG2 };
const float  total_Track_distance = TOTAL_TRACK_DISTANCE_KM;   // Defined here

// This variable must be defined here for the linker to find it
uint16_t VCCTimeout = 5000;

bool gps_hasFix = false;
bool gps_validLocation = false;
bool gps_validTime = false;
bool gps_validSats = false;

float gps_lat = 0;
float gps_lon = 0;

// --------------------- Global Variables -------------------------
uint8_t gps_hours   = 0;
uint8_t gps_minutes = 0;
uint8_t gps_seconds = 0;


uint8_t gps_sats = 0;

// -- LAP & DISTANCE METRICS --
uint16_t		gps_currentLap       	= 0;
float   		gps_lapDistance_km   	= 0.0f;
float   		gps_totalDistance_km 	= 0.0f;
float 			gps_speed_kmh 			= 0.0;
static float 	fsm_speed_kmh = 0.0;
float 			lap_progress_ratio 		= 0.0f;

// Physics & State Variables
//static float gps_lat = 0, gps_lon = 0;
static float prev_lat = 0, prev_long = 0;
static bool have_prev = false;

static uint32_t prev_time_ms = 0;
static uint32_t last_kf_ms = 0;
static uint32_t last_lap_ms = 0;

// Stationary FSM
static uint32_t stationary_since_ms = 0;
static bool is_stationary = false;
static bool stationary_confirmed = false;
static bool stationary_lock_applied = false;

// Lap Logic Flags
static bool start_crossed_once = false;
static bool start_armed = false;
static int prev_side = 0;
static int curr_side = 0;

// ============ GPS Lap Flags =============
static bool lap_gate_ok = false;
static bool moving     = false;
static bool crossed     = false;
static bool forward     = false;
static bool side_initialized = false;



/* Helper: Degree to Radian */
static float deg2radf(float d) { return d * M_PI / 180.0; }

/* --- Haversine implementation --- */
static float haversine_km(float lat1, float lon1,
                          float lat2, float lon2)
{
    const float R = 6371.0f;

    float dlat = deg2radf(lat2 - lat1);
    float dlon = deg2radf(lon2 - lon1);

    float a = sinf(dlat * 0.5f) * sinf(dlat * 0.5f) +
              cosf(deg2radf(lat1)) *
              cosf(deg2radf(lat2)) *
              sinf(dlon * 0.5f) * sinf(dlon * 0.5f);

    return R * 2.0f * atan2f(sqrtf(a), sqrtf(1.0f - a));
}

void API_GPS_Init(void) {

	#if PROFILE_PIPELINE == 1
        // Enable the DWT cycle counter
        DEMCR |= 0x01000000;  // Enable Trace
        DWT_CYCCNT = 0;       // Reset counter
        DWT_CTRL |= 1;        // Start counter
    #endif

    lwgps_init(&hgps);

	#if GPS_DEBUG == 1
        uart_printf("GPS Init\n");
    #endif
    GPSKalman_Init(&kfGPS, 0, 0); // Will re-init on first fix
    Kalman_Init(&kfSpeed, SPEED_Q, SPEED_R, SPEED_INIT);

    have_prev = false;
    gps_currentLap = 0;
    gps_totalDistance_km = 0.0f;
    gps_lapDistance_km = 0.0f;
}

void API_GPS_Laps_Counter(void) {
    static float lat_scale = 110540.0f;
    float lon_scale = 111320.0f * cosf(deg2radf(StartLine_lat[0]));
    lap_progress_ratio = gps_lapDistance_km / TOTAL_TRACK_DISTANCE_KM;

    // Vector calculations
    float dx_line = (StartLine_long[1] - StartLine_long[0]) * lon_scale;
    float dy_line = (StartLine_lat[1]  - StartLine_lat[0])  * lat_scale;
    float dx_pos  = (gps_lon - StartLine_long[0]) * lon_scale;
    float dy_pos  = (gps_lat - StartLine_lat[0])  * lat_scale;

    float cross = dx_line * dy_pos - dy_line * dx_pos;
    curr_side = (cross >= 0) ? 1 : -1;
    float dist_m = fabsf(cross) / (sqrtf(dx_line*dx_line + dy_line*dy_line) + 1e-6f);

    // Dot Calculation
    float vx = kfGPS.vlon;
    float vy = kfGPS.vlat;

    float v_norm = sqrtf(vx*vx + vy*vy);
    float l_norm = sqrtf(dx_line*dx_line + dy_line*dy_line);

    float dir_dot = 0.0f;

    if (gps_speed_kmh > WALK_MIN_KMH &&
        v_norm > 0.2f &&
        l_norm > 1.0f)
    {
        dir_dot = (vx/v_norm)*(dx_line/l_norm) +
                  (vy/v_norm)*(dy_line/l_norm);
    }

    forward = (dir_dot > DIR_DOT_THRESHOLD);

    lap_gate_ok = (dist_m < LAP_RADIUS_M);
    moving = (gps_speed_kmh > WALK_MIN_KMH);
    crossed = (curr_side != prev_side);
    uint32_t now = HAL_GetTick();

    if (!side_initialized) {
        if (moving) {
            prev_side = curr_side;
            side_initialized = true;
        }
        return;
    }

    // Ported Start Sequence
    if (!start_armed) {
        if (!start_crossed_once && crossed && lap_gate_ok && moving && (now - last_lap_ms > LAP_COOLDOWN_MS)) {
            start_crossed_once = true;
            gps_lapDistance_km = 0.0f;
            last_lap_ms = now;
        }
        if (start_crossed_once && dist_m > (LAP_RADIUS_M * 1.5f) && moving) {
            prev_side = curr_side;
            start_armed = true;
            last_lap_ms = now;
        }
        return;
    }

    // Ported Lap Counting
    if (crossed && lap_gate_ok && moving && lap_progress_ratio > MIN_LAP_PROGRESS_RATIO && (now - last_lap_ms > LAP_COOLDOWN_MS)) {
        gps_currentLap++;
        gps_lapDistance_km = 0.0f;
        last_lap_ms = now;
    }

    if (gps_lapDistance_km > MIN_LAP_PROGRESS_RATIO && !lap_gate_ok) {
        prev_side = curr_side;
    }
}

static void API_Calc_Physics(float rawLat, float rawLon) {
    uint32_t now_ms = HAL_GetTick();


    // 1. Kalman Position Filter
    if (!kfGPS.initialized) {
        GPSKalman_Init(&kfGPS, rawLat, rawLon);
        kfGPS.initialized = true;
        gps_lat = rawLat; gps_lon = rawLon;
        last_kf_ms = now_ms;
    } else {
        float dt_kf = (now_ms - last_kf_ms) * 0.001f;
        last_kf_ms = now_ms;
        if (dt_kf < 0.001f) dt_kf = 0.001f;
        GPSKalman_Update(&kfGPS, rawLat, rawLon, dt_kf);
        gps_lat = kfGPS.lat;
        gps_lon = kfGPS.lon;
    }

    if (!have_prev) {
        prev_lat = gps_lat; prev_long = gps_lon;
        prev_time_ms = now_ms;
        have_prev = true;
        return;
    }

    // 2. Speed Source Selection
    float delta_km = haversine_km(prev_lat, prev_long, gps_lat, gps_lon);
    float dt_s = (now_ms - prev_time_ms) * 0.001f;
    if (dt_s <= 0) dt_s = 1e-6;

    fsm_speed_kmh = lwgps_to_speed(hgps.speed, LWGPS_SPEED_KPH);
    bool accepted_step = (delta_km >= MIN_STEP_KM && delta_km <= MAX_STEP_KM);

    bool fsm_allowed = (hgps.sats_in_use >= MIN_SAT);

    // Speed FSM Logic
    if (hgps.sats_in_use >= MIN_SAT) {
        gps_speed_kmh = (float)Kalman_Update(&kfSpeed, fsm_speed_kmh);
    } else if (accepted_step) {
        gps_speed_kmh = (delta_km / dt_s) * 3600.0f;
    } else {
        gps_speed_kmh *= SPEED_DECAY_RATIO;
    }

    // 3. Stationary State Machine
    stationary_confirmed = false;
    if (!is_stationary) {
        if (fsm_speed_kmh < STATIONARY_ENTER_KMH) {
            is_stationary = true;
            stationary_since_ms = now_ms;
        }
    } else {
        if (fsm_speed_kmh > STATIONARY_EXIT_KMH) is_stationary = false;
    }

    if (is_stationary && (now_ms - stationary_since_ms >= STATIONARY_TIME_MS)) {
        stationary_confirmed = true;
    }

    if (stationary_confirmed) {
        gps_speed_kmh = 0.0f;
        kfGPS.vlat = 0.0f; kfGPS.vlon = 0.0f;
        if (!stationary_lock_applied) {
            kfGPS.P[0][0] *= 0.3f; kfGPS.P[1][1] *= 0.3f;
            stationary_lock_applied = true;
        }
    } else {
        stationary_lock_applied = false;
    }

    // 4. Distance Fusion
    float ds_fused_km = 0.0f;
    float ds_speed_km = (gps_speed_kmh * (float)dt_s) / 3600.0f;

    if (!stationary_confirmed && gps_speed_kmh >= WALK_MIN_KMH) {
        if (gps_speed_kmh < WALK_MAX_KMH) {
            ds_fused_km = ds_speed_km;
        } else {
            ds_fused_km = accepted_step ? (INSTENTANOUS_SPEED_TRUST * ds_speed_km + HAVERSINE_TRUST * (float)delta_km) : ds_speed_km;
        }
        gps_totalDistance_km += ds_fused_km;
        gps_lapDistance_km += ds_fused_km;
        API_GPS_Laps_Counter();
    }

    if (!stationary_confirmed) {
        prev_lat = gps_lat; prev_long = gps_lon;
        prev_time_ms = now_ms;
    }
}

void API_GPS_Update(uint8_t *raw_buffer, uint16_t len) {

	// Static tracker for the STM32's internal millisecond clock
	    static uint32_t last_process_ms = 0;
	#if GPS_DEBUG == 1
        //uart_printf("GPS Read\n");
        static char no_fix_print =0; // to print no fix NOFIX_NUM times

    #endif
        // 1. Process the incoming string
            uint8_t process_result = lwgps_process(&hgps, raw_buffer, len);


            // 2. Only run the heavy math and print IF the parser just finished a complete statement block.
            // lwgps_process returns 1 when it successfully parses a valid statement.
            if (process_result == 1 && hgps.is_valid && hgps.fix > 0) {
			#if PROFILE_PIPELINE == 1
                uint32_t start_cycles = DWT_CYCCNT;
            #endif
            	uint32_t current_ms = HAL_GetTick();

            	// THE CONFIGURABLE THROTTLE:
            	// Checks if enough milliseconds have passed based on your SYSTEM_GPS_HZ setting
            	if ((current_ms - last_process_ms) >= GPS_PROCESS_PERIOD_MS) {

            		last_process_ms = current_ms;

                gps_lat = hgps.latitude;
                gps_lon = hgps.longitude;
                gps_hasFix = hgps.is_valid;
                gps_validLocation = hgps.is_valid;
                #if GPS_DEBUG == 1
                    uart_printf("Lat: %.8f | Lon: %.8f\r\n", gps_lat, gps_lon);
                    no_fix_print = 0;
                #endif
                API_Calc_Physics(hgps.latitude, hgps.longitude);

                gps_sats = hgps.sats_in_use;
                gps_hours   = hgps.hours;
                gps_minutes = hgps.minutes;
                gps_seconds = hgps.seconds;

                gps_validLocation = hgps.is_valid;
                gps_validTime     = hgps.is_valid;
                gps_validSats     = (hgps.sats_in_use >= MIN_SAT);
                gps_hasFix        = hgps.is_valid;

                #if GPS_DEBUG == 1
                    // Use \r\n to prevent the staircase effect on the terminal
                    uart_printf("GPS STATUS: ✅ FIX | Lat: %.8f | Lon: %.8f\r\n", gps_lat, gps_lon);

                    // Note: I added the current date here too, just to verify it's pulling fresh data!
                    uart_printf("UTC: %02d:%02d:%02d | Date: %02d/%02d/%02d\r\n",
                                 gps_hours, gps_minutes, gps_seconds,
                                 hgps.date, hgps.month, hgps.year);

                    uart_printf("Sats: %d\r\n", gps_sats);
                    uart_printf("Lap: %d | Lap dist: %.2f m\r\n", gps_currentLap, (gps_lapDistance_km * 1000.0));
                    uart_printf("Total Distance: %.2f m | Speed: %.2f km/h\r\n", (gps_totalDistance_km * 1000.0), gps_speed_kmh);
                    uart_printf("Raw Speed: %.2f km/h\r\n", fsm_speed_kmh);
                    uart_printf("------------------\r\n");

                    no_fix_print = 0;

						#if LAP_DEBUG == 1
                    uart_printf("Current Side: %d | Lap Gate: %d | Moving: %d\r\n", curr_side, lap_gate_ok, moving);
                    uart_printf("Crossed: %d | Forward: %d | Side Init: %d\r\n", crossed, forward, side_initialized);
                #endif
				#if PROFILE_PIPELINE == 1
                uint32_t end_cycles = DWT_CYCCNT;
                // Since the F103 is running at 64 MHz, 64 cycles = 1 microsecond.
                // Note: Change '64' to '72' if your clock tree is actually 72MHz!
                uint32_t total_us = (end_cycles - start_cycles) / 64;
                uart_printf("Pipeline Time: %lu us\r\n\n", total_us);
            #endif
            #endif
        } // <-- Closes the throttle check
    } // <-- Closes the process_result check
    else if (hgps.fix == 0 || !hgps.is_valid) { // <-- Now safely attached to the parser output!
        #if GPS_DEBUG == 1
            if(no_fix_print < NO_FIX_NUM){
                uart_printf("GPS STATUS: ❌ NO FIX\r\n");
                no_fix_print++;
            }
        #endif
    }
}
