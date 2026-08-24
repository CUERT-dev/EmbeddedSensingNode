/*
 * RPM.c
 *
 *  Created on: Dec 10, 2025
 *      Author: miro
 */

#include "RPM.h"
#include <stdlib.h> // Added for abs() used in encoder mode

const uint32_t PulsesPerRevolution = PULSES_PER_REV_INIT_VALUE;  // Set how many pulses there are on each revolution. Default: 2.

// Variables for smoothing tachometer:
float readings[numReadings];  // The input.
unsigned long readIndex = 0;  // The index of the current reading.
float total = 0.0f;  // The running total.

// Variables for Timer Encoder Mode timing and counting:
uint32_t LastTickTime = 0;     // Stores the last time we measured the pulses to calculate the period.
int32_t LastEncoderCount = 0;  // Stores the last timer counter value so we have something to compare with.

float LastCalculatedRPM = 0.0f;     // Stores the last RPM calculation to output between the 50ms updates.
float LastCalculatedAverage = 0.0f; // Stores the last Average calculation to output between the 50ms updates.
float LastDeltaPulses = 0.0f;

// ==============================================================================
// SHARED INITIALIZATION (Used by both modes)
// ==============================================================================
void RPM_Init(void)
{
    // Start the timer in encoder mode on both channels
    HAL_TIM_Encoder_Start(&RPM_HTIM, TIM_CHANNEL_ALL);

    LastTickTime = HAL_GetTick(); // Stores the current ms so the next time we calculate we have a baseline.
    LastEncoderCount = __HAL_TIM_GET_COUNTER(&RPM_HTIM);
}


// ==============================================================================
// MODE 1: VALUE ONLY (TIMER ENCODER MODE)
// ==============================================================================
#if RPM_CURRENT_MODE == RPM_MODE_VALUE

void RPM_Get_Readings(float *RPM, float *average)
{
    uint32_t CurrentTick = HAL_GetTick();
    uint32_t TimeDelta = CurrentTick - LastTickTime; // Current time minus the old time when the last check happened.

    // We calculate RPM periodically (e.g., every 50ms) to ensure enough pulses are counted
    // for an accurate reading, similar to how we averaged periods previously.
    if (TimeDelta >= 50)
    {
        uint32_t CurrentCount = __HAL_TIM_GET_COUNTER(&RPM_HTIM);

        // The encoder timer is 16-bit. Use modulo-65536 arithmetic so the
        // counter wraps correctly and does not create a fake RPM spike.

        int32_t DeltaPulses = (int32_t)((uint16_t)CurrentCount - (uint16_t)LastEncoderCount);
        LastDeltaPulses = (float)DeltaPulses;

        // Calculate the RPM as a floating-point value so fractional RPM can be displayed.
        float RawRPM = ((float)abs(DeltaPulses) * 60000.0f) / ((float)TimeDelta * (float)PulsesPerRevolution);
        LastCalculatedRPM = RawRPM;

        // Smoothing RPM:
        total = total - readings[readIndex];  // Advance to the next position in the array. (Subtract oldest reading)
        readings[readIndex] = LastCalculatedRPM;  // Takes the value that we are going to smooth.
        total = total + readings[readIndex];  // Add the reading to the total.
        readIndex = readIndex + 1;  // Advance to the next position in the array.

        if (readIndex >= numReadings)  // If we're at the end of the array:
        {
            readIndex = 0;  // Reset array index.
        }

        // Calculate the average as a float, keeping the fractional part.
        LastCalculatedAverage = total / (float)numReadings;

        // Save current values for the next cycle
        LastEncoderCount = CurrentCount;
        LastTickTime = CurrentTick;
    }

    // Always pass out the last calculated absolute values so it doesn't output 0 between the 50ms intervals
    *RPM = LastCalculatedRPM;
    *average = LastCalculatedAverage;
}

// ==============================================================================
// MODE 2: DIRECTION AND VALUE (TIMER ENCODER MODE)
// ==============================================================================
#elif RPM_CURRENT_MODE == RPM_MODE_DIRECTION

int8_t LastCalculatedDirection = 0;

void RPM_Get_Readings(float *RPM, float *average)
{
    uint32_t CurrentTick = HAL_GetTick();
    uint32_t TimeDelta = CurrentTick - LastTickTime; // Current time minus the old time

    // Calculate RPM periodically (every 50ms or more)
    if (TimeDelta >= 50)
    {
        uint32_t CurrentCount = __HAL_TIM_GET_COUNTER(&RPM_HTIM);

        // Handle 16-bit timer overflow/underflow safely

        int32_t DeltaPulses = (int32_t)((int16_t)((uint16_t)CurrentCount - (uint16_t)LastEncoderCount));
        LastDeltaPulses = (float)DeltaPulses;

        // Determine Direction cleanly without standard abs() function side-effects
        if (DeltaPulses > 0) {
            LastCalculatedDirection = 1;
        } else if (DeltaPulses < 0) {
            LastCalculatedDirection = -1;
        } else {
            LastCalculatedDirection = 0; // Stopped
        }

        // Get absolute value of pulses cleanly
        int32_t AbsPulses = (DeltaPulses < 0) ? -DeltaPulses : DeltaPulses;

        // Flip the sign if your wiring/rotation convention makes the encoder direction opposite.
        LastCalculatedDirection *= RPM_DIRECTION_INVERT;

        // Calculate the RPM using explicit float values to avoid truncation or unexpected spikes
        float RawRPM = ((float)AbsPulses * 60000.0f) / ((float)TimeDelta * (float)PulsesPerRevolution);
        LastCalculatedRPM = RawRPM;

        // Smoothing RPM:
        total = total - readings[readIndex];      // Subtract oldest reading
        readings[readIndex] = LastCalculatedRPM;  // Save new reading
        total = total + readings[readIndex];      // Add the reading to the total
        readIndex = readIndex + 1;                // Advance index

        if (readIndex >= numReadings)  
        {
            readIndex = 0;  // Reset array index
        }

        // Calculate the average
        LastCalculatedAverage = total / (float)numReadings;

        // Save current values for the next cycle
        LastEncoderCount = CurrentCount;
        LastTickTime = CurrentTick;
    }

    // Always pass out the last calculated values with direction applied
    *RPM = (float)LastCalculatedDirection * LastCalculatedRPM;
    *average = (float)LastCalculatedDirection * LastCalculatedAverage;
}

#endif

float RPM_Get_Pulses(void)
{
    return LastDeltaPulses;
}

