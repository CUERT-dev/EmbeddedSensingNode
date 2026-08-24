/*
 * RPM.h
 *
 *  Created on: Dec 10, 2025
 *      Author: Salah_Waheed, Youssef Khaled, Basel shrief
 */
#ifndef INC_RPM_H_
#define INC_RPM_H_

#include "RPM_cfg.h"

void RPM_Init(void);

#if RPM_CURRENT_MODE == RPM_MODE_VALUE
    // Value Mode: We only care about absolute speed
    void RPM_Get_Readings(float *RPM, float *average);

#elif RPM_CURRENT_MODE == RPM_MODE_DIRECTION
    // Direction Mode: We care about speed AND direction
    void RPM_Get_Readings(float *RPM, float *average);
#endif
    float RPM_Get_Pulses(void);
#endif /* INC_RPM_H_ */
