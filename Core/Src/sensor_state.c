#include "sensor_state.h"
#include "FreeRTOS.h"
#include "main.h"
#include "task.h"
void SensorState_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}
SensorStamp SensorState_Stamp(uint8_t valid)
{
    return (SensorStamp){.cycles = DWT->CYCCNT, .timestamp_ms = HAL_GetTick(), .valid = valid};
}
/* Single writer per sensor; readers copy the published buffer in a bounded
 * critical section so the writer cannot recycle it during the copy. */
#define DEFINE_STATE(name, type)                                                                   \
    static type name##_slots[2];                                                                   \
    static uint8_t name##_active;                                                                  \
    void SensorState_Write##name(type value)                                                       \
    {                                                                                              \
        uint8_t next = name##_active ^ 1U;                                                         \
        value.stamp.sequence = name##_slots[name##_active].stamp.sequence + 1U;                    \
        name##_slots[next] = value;                                                                \
        taskENTER_CRITICAL();                                                                      \
        name##_active = next;                                                                      \
        taskEXIT_CRITICAL();                                                                       \
    }                                                                                              \
    type SensorState_Read##name(void)                                                              \
    {                                                                                              \
        taskENTER_CRITICAL();                                                                      \
        type result = name##_slots[name##_active];                                                 \
        taskEXIT_CRITICAL();                                                                       \
        return result;                                                                             \
    }
DEFINE_STATE(IMU, IMU_State)
DEFINE_STATE(Compass, Compass_State)
DEFINE_STATE(GNSS, GNSS_State)
DEFINE_STATE(Fusion, Fusion_State)