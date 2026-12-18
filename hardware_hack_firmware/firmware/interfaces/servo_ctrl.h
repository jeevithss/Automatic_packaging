/** @file servo_ctrl.h
 * @brief Diverter positions on the servo-owned 50Hz LEDC timer.
 */
#ifndef SERVO_CTRL_H
#define SERVO_CTRL_H
#include <stdbool.h>
typedef enum { SERVO_NEUTRAL, SERVO_ACCEPT, SERVO_REJECT } servo_position_t;
/** @brief Initialize independent servo timer/channel at neutral.
 * @return true on success, false on repeat initialization or SDK failure.
 * @pre STBY is LOW. Call once from boot task.
 */
bool servo_ctrl_init(void);
/** @brief Apply a specified pulse without waiting for mechanical settling.
 * @param[in] position Neutral 90, accept 45, or reject 135 degrees.
 * @return true on success; false for invalid position, missing init or SDK error.
 * @pre Motor motion stopped; FSM owns calls and settling delays.
 */
bool servo_ctrl_set(servo_position_t position);
/** @brief Run an explicitly enabled one-shot neutral/accept/reject/neutral bench sweep.
 * @return true if disabled or all commands succeed; false on actuator/disable failure.
 * @pre Boot completed; call before starting network/FSM tasks with mechanism clear.
 * @post STBY remains LOW; on failure attempts neutral. Blocks for four hold intervals.
 * @note Logs requested pulses only; user observation establishes physical movement.
 */
bool servo_ctrl_bench_test(void);
#endif
