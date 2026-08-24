#include "kalman_filter.h"

// Initialize Kalman filter
void Kalman_Init(KalmanFilter *kf, float q, float r, float initial_value)
{
    kf->Q = q;               // Process noise
    kf->R = r;               // Measurement noise
    kf->P = 1.0f;            // Initial estimation error
    kf->K =  0.0f;            // Initial Kalman gain
    kf->X = initial_value;   // Initial state estimate
}




// Update filter with new measurement
float Kalman_Update(KalmanFilter *kf, float measurement)
{
    // Prediction update
    kf->P = kf->P + kf->Q;

    // Measurement update
    kf->K = kf->P / (kf->P + kf->R);
    kf->X = kf->X + kf->K * (measurement - kf->X);

    // Update covariance
    kf->P = (1.0f - kf->K) * kf->P;

    return kf->X;
}



// ---------------------------
// Internal Helper: Deadband Application
// ---------------------------
/**
 * @brief Applies a deadband filter to suppress small values below a threshold.
 * @param value Input float value (e.g., filtered gyro rate).
 * @param threshold The absolute value below which the output is set to zero.
 * @return float The deadband-applied value.
 */
float applyDeadband(float value, float threshold) {
  // Calculate absolute value manually without using math.h's fabs()
  float abs_value = (value < 0.0f) ? -value : value;

  if (abs_value < threshold) {
    return 0.0f;
  }
  return value;
}
// =========================================================
//            GPS KALMAN (MODIFIED)
// =========================================================

void GPSKalman_Init(GPSKalman *kf, float lat0, float lon0)
{
    kf->lat  = lat0;
    kf->lon  = lon0;
    kf->vlat = 0.0f;
    kf->vlon = 0.0f;
    kf->initialized = false;

    // Covariance initial values
    memset(kf->P, 0, sizeof(kf->P));
    kf->P[0][0] = BASE_P;
    kf->P[1][1] = BASE_P;
    kf->P[2][2] = BASE_P;
    kf->P[3][3] = BASE_P;

    kf->Q = BASE_Q;         // Set to our new Base Q
    kf->R = BASE_R;           // GPS noise (meters) - standard deviation
}

// THIS IS THE COMPLETELY UPDATED FUNCTION
void GPSKalman_Update(GPSKalman *kf, float lat_meas, float lon_meas, float dt)
{
	if (dt <= 0.0f) {
	    return;
	}

    // Calculate current estimated speed magnitude (m/s)
	float current_speed_ms =
	    sqrtf(kf->vlat * kf->vlat + kf->vlon * kf->vlon);


    // ------------------------------------------
    // 1) DYNAMIC TUNING (Stationary Detection)
    // ------------------------------------------
    float vel_smoothing;

    if (current_speed_ms < MOTION_THRESHOLD_MS) {
        // STATIONARY / DRIFTING:
        // We are moving very slowly, so assume it's just noise.
        // 1. Reduce Process Noise (Q): Trust the "stop" state more than GPS.
        kf->Q = BASE_Q / BASE_Q_REDUCE;

        // 2. Heavy Velocity Smoothing: New measurements barely affect speed.
        vel_smoothing = HEAVY_VELOCITY_SMOOTHING;
    } else {
        // MOVING:
        // Standard parameters
        kf->Q = BASE_Q;
        vel_smoothing = MOTION_VELOCITY_SMOOTHING; // More responsive (was 0.2f originally)
    }

    // -----------------------------
    // 2) PREDICTION
    // -----------------------------
    // Apply "Friction" to velocity to kill ghost momentum
    kf->vlat *= VELOCITY_DECAY;
    kf->vlon *= VELOCITY_DECAY;

    // Project Position
    kf->lat  += kf->vlat * dt / DEG2M_LAT;
    kf->lon  += kf->vlon * dt / DEG2M_LON(kf->lat);

    // Covariance prediction
    kf->P[0][0] += kf->Q;
    kf->P[1][1] += kf->Q;

    // -----------------------------
    // 3) MEASUREMENT UPDATE
    // -----------------------------
    float meas_lat_m = (lat_meas - kf->lat) * DEG2M_LAT;
    float meas_lon_m = (lon_meas - kf->lon) * DEG2M_LON(kf->lat);

    // Kalman gain
    float K_lat = kf->P[0][0] / (kf->P[0][0] + kf->R);
    float K_lon = kf->P[1][1] / (kf->P[1][1] + kf->R);

    // Update Position Estimates
    kf->lat  += (K_lat * meas_lat_m) / DEG2M_LAT;
    kf->lon  += (K_lon * meas_lon_m) / DEG2M_LON(kf->lat);

    // -----------------------------
    // 4) VELOCITY UPDATE (Dynamic)
    // -----------------------------
    // Instantaneous velocity suggested by this single measurement
    float inst_vlat = meas_lat_m / dt;
    float inst_vlon = meas_lon_m / dt;

    // Apply the dynamic smoothing factor calculated in Step 1
    kf->vlat = (inst_vlat * vel_smoothing) + (kf->vlat * (1.0f - vel_smoothing));
    kf->vlon = (inst_vlon * vel_smoothing) + (kf->vlon * (1.0f - vel_smoothing));

    // Update covariance
    kf->P[0][0] *= (1.0f - K_lat);
    kf->P[1][1] *= (1.0f - K_lon);
}

double applyDeadbandDouble(double value, double threshold)
{
    double abs_value = (value < 0.0) ? -value : value;
    if (abs_value < threshold)
        return 0.0;
    return value;
}


