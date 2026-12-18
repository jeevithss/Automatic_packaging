/** @file sensor_logic.c
 * @brief Pure sensor qualification; no SDK or shared-state ownership.
 */
#include "sensor_logic.h"
#include <stddef.h>
void sensor_logic_init(sensor_logic_t *state)
{
    if (state != NULL)
    {
        *state = (sensor_logic_t){ .ultrasonic_cm = -1.0f };
    }
}
void sensor_logic_ir(sensor_logic_t *state, bool present, uint32_t now_ms, uint32_t debounce_ms)
{
    if ((state == NULL) || (debounce_ms == 0U) || (debounce_ms > INT32_MAX))
    {
        return;
    }
    if (present != state->candidate_present)
    {
        state->candidate_present = present;
        state->candidate_since_ms = now_ms;
    }
    if ((present != state->is_present) &&
        ((uint32_t)(now_ms - state->candidate_since_ms) >= debounce_ms))
    {
        state->is_present = present;
        if (present)
        {
            state->falling_pending = true;
        }
    }
}
bool sensor_logic_sample(sensor_logic_t *state, uint32_t echo_us, float threshold_cm,
                         uint32_t required_count, float us_per_cm)
{
    if ((state == NULL) || !(threshold_cm > 0.0f) || (required_count == 0U) || !(us_per_cm > 0.0f))
    {
        return false;
    }
    if (echo_us == 0U)
    {
        state->ultrasonic_cm = -1.0f;
        state->low_count = 0U;
        return false;
    }
    state->ultrasonic_cm = (float)echo_us / us_per_cm;
    if (state->ultrasonic_cm < threshold_cm)
    {
        if (state->low_count < required_count)
        {
            ++state->low_count;
        }
        if ((state->low_count >= required_count) && !state->bin_full)
        {
            state->bin_full = true;
            return true;
        }
    }
    else
    {
        state->low_count = 0U;
        state->bin_full = false;
    }
    return false;
}
