/** @file sensor_logic.h
 * @brief Portable debounce and consecutive-distance policy; caller owns state.
 */
#ifndef SENSOR_LOGIC_H
#define SENSOR_LOGIC_H
#include <stdbool.h>
#include <stdint.h>
typedef struct
{
    bool is_present;
    bool candidate_present;
    bool falling_pending;
    uint32_t candidate_since_ms;
    uint32_t low_count;
    bool bin_full;
    float ultrasonic_cm;
} sensor_logic_t;
/** @brief Initialize clear IR baseline and unavailable distance.
 * @param[out] state Non-null caller-owned state; NULL is ignored.
 */
void sensor_logic_init(sensor_logic_t *state);
/** @brief Debounce both levels with unsigned 32-bit elapsed milliseconds.
 * @param[in,out] state Caller-owned state; NULL is ignored.
 * @param[in] present Raw active-LOW input interpreted as presence.
 * @param[in] now_ms Wrapping milliseconds; calls must be less than 2^31 ms apart.
 * @param[in] debounce_ms Qualification interval, 1 through 2^31-1 ms.
 * @note A continuous LOW yields one latched falling event until a qualified HIGH.
 */
void sensor_logic_ir(sensor_logic_t *state, bool present, uint32_t now_ms, uint32_t debounce_ms);
/** @brief Update bin state; invalid samples reset count but preserve warning latch.
 * @param[in,out] state Caller-owned state; NULL ignored.
 * @param[in] echo_us Positive valid pulse width or zero for invalid sample.
 * @param[in] threshold_cm Strict less-than bin threshold in cm, positive.
 * @param[in] required_count Positive number of consecutive samples.
 * @param[in] us_per_cm Positive ultrasonic scale in microseconds/cm.
 * @return true only on transition into bin-full.
 */
bool sensor_logic_sample(sensor_logic_t *state, uint32_t echo_us, float threshold_cm,
                         uint32_t required_count, float us_per_cm);
#endif
