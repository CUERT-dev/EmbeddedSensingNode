/*
 * RPM_cfg.h
 *
 *  Created on: Dec 10, 2025
 *      Author: miro
 */

#ifndef INC_RPM_CFG_H_
#define INC_RPM_CFG_H_

#include "main.h"

// --- OPERATION MODES ---
#define RPM_MODE_VALUE      0   // Uses EXTI to measure time between pulses (RPM only)
#define RPM_MODE_DIRECTION  1   // Uses Timer Encoder Mode (RPM + Direction)

// ---> CHANGE THIS TO SWITCH MODES <---
#define RPM_CURRENT_MODE    RPM_MODE_DIRECTION

// Set to -1 if the encoder direction is reversed in your hardware setup.
// Set to 1 for the normal sign convention.
#define RPM_DIRECTION_INVERT   (-1)


extern TIM_HandleTypeDef htim3;
#define RPM_HTIM		htim3

///////////////
// Calibration:
///////////////

#define numReadings 	26		   // Number of samples for smoothing. The higher, the more smoothing, but it's going to
								   // react slower to changes. 1 = no smoothing. Default: 2
// Calibration for smoothing RPM:
#define PULSES_PER_REV_INIT_VALUE	  4000  // Set how many pulses there are on each revolution.
											// THE REASON ITS 4 TIMES ITS DUE TO THE TIMER ENCODER SETTINGS ITS CURRENTLY MADE TO ENCODER MODE TI1 & TI2
											// Look at the sticker on your Omron encoder (or its datasheet). It will have a rating called PPR (Pulses Per Revolution) or CPT (Counts Per Turn). Standard Omron values are usually 360, 400, 500, 1000, or 2000.

											/*If your sticker says 1000 PPR, change your code to:
											#define PULSES_PER_REV_INIT_VALUE 4000

											If your sticker says 500 PPR, change your code to:
											#define PULSES_PER_REV_INIT_VALUE 2000

											If your sticker says 360 PPR, change your code to:
											#define PULSES_PER_REV_INIT_VALUE 1440
											*/


// We get the RPM by measuring the time between 2 or more pulses so the following will set how many pulses to
// take before calculating the RPM. 1 would be the minimum giving a result every pulse, which would feel very responsive
// even at very low speeds but also is going to be less accurate at higher speeds.
// With a value around 10 you will get a very accurate result at high speeds, but readings at lower speeds are going to be
// farther from each other making it less "real time" at those speeds.
// There's a function that will set the value depending on the speed so this is done automatically.

#define AMOUNT_OF_READINGS_INIT_VALUE  2000

#define ZERO_TIMEOUT_INIT_VALUE  100000     // For high response time, a good value would be 100000.
											// For reading very low RPM, a good value would be 300000

// If the period between pulses is too high, or even if the pulses stopped, then we would get stuck showing the
// last value instead of a 0. Because of this we are going to set a limit for the maximum period allowed.
// If the period is above this value, the RPM will show as 0.
// The higher the set value, the longer lag/delay will have to sense that pulses stopped, but it will allow readings
// at very low RPM.
// Setting a low value is going to allow the detection of stop situations faster, but it will prevent having low RPM readings.
// The unit is in microseconds.

    // WHEEL_RATIO = SmallWheelDiameter / BigWheelDiameter in CM Ratio
    #define WHEEL_RATIO  (6.5f/14.0f)




#endif /* INC_RPM_CFG_H_ */
