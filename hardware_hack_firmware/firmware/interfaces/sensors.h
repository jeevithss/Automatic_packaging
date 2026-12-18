/** @file sensors.h
 * @brief Thread-safe sensor snapshots; platform owns acquisition resources.
 */
#ifndef SENSORS_H
#define SENSORS_H
#include <stdbool.h>
typedef struct
{
    bool ir_triggered;
    bool bin_full;
    float ultrasonic_cm;
} sensors_snapshot_t;
/** @brief Start single sensor task and echo interrupt acquisition.
 * @return true on successful initialization; false on any resource failure or repeat call.
 * @pre Boot GPIO setup succeeded; call once from task context.
 * @post Background measurements run even when network credentials are unset.
 */
bool sensors_start(void);
/** @brief Copy current state and optionally consume the falling-edge latch.
 * @param[out] snapshot Borrowed destination, valid for call; NULL returns false.
 * @param[in] consume_event Clear falling latch when true; only FSM should consume.
 * @return Latched falling event before optional clear; false for NULL.
 * @note Task-context, bounded critical section; does not wait for echo.
 */
bool sensors_snapshot(sensors_snapshot_t *snapshot, bool consume_event);
#endif
