#ifndef LIS2MDL_CALIBRATION_H
#define LIS2MDL_CALIBRATION_H

#define LIS2MDL_CALIBRATION_STATE 0U
#define LIS2MDL_CALIBRATION_OFFSET_NT                                                              \
    {                                                                                              \
        0.0f, 0.0f, 0.0f                                                                           \
    }
#define LIS2MDL_CALIBRATION_MATRIX                                                                 \
    {                                                                                              \
        {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f},                                                    \
        {                                                                                          \
            0.0f, 0.0f, 1.0f                                                                       \
        }                                                                                          \
    }

#endif
