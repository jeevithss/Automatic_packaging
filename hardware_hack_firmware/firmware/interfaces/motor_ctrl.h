/** @file motor_ctrl.h
 * @brief Paired belt actuator contract; one FSM task owns normal operations.
 */
#ifndef MOTOR_CTRL_H
#define MOTOR_CTRL_H
#include <stdbool.h>
#include <stdint.h>
/** @brief Initialize motor timer/channels only when GPIO15 is commissioned.
 * @return true for successful initialization or intentional commissioning inhibit;
 * false on SDK failure. Call once after safe boot GPIO setup.
 */
bool motor_ctrl_init(void);
/** @brief Immediately lower STBY and invalidate active motion authorization.
 * @return true when STBY LOW write succeeds; false on GPIO failure.
 * @note Task-context safety path independent of FSM; never waits for a ramp.
 */
bool motor_ctrl_disable(void);
/** @brief Atomically revoke drive permission and lower STBY on network events.
 * @param[in] has_ip True permits a later explicit arm; false forbids arming.
 * @return true if STBY LOW succeeded, false on GPIO failure.
 * @note Task-context, serialized with motor_ctrl_arm; never starts motion.
 */
bool motor_ctrl_network(bool has_ip);
/** @brief Authorize stationary outputs and raise STBY after external readiness checks.
 * @return true on success; false if uncommissioned, not initialized or SDK failure.
 * @pre Caller has established IP readiness and HTTP startup. FSM task only.
 */
bool motor_ctrl_arm(void);
/** @brief Begin a paired soft-start from zero duty.
 * @param[in] reverse True for reverse; false for forward.
 * @param[in] now_ms Wrapping 32-bit milliseconds; intervals less than 2^31 ms.
 * @return true if accepted, false when unarmed, busy or SDK failure.
 * @note Non-blocking FSM task API; call motor_ctrl_tick periodically.
 */
bool motor_ctrl_start(bool reverse, uint32_t now_ms);
/** @brief Enter short-brake or immediate coast state for both motors.
 * @param[in] brake True selects timed 80ms short-brake; false selects coast.
 * @param[in] now_ms Wrapping milliseconds.
 * @return true on success; false when unarmed or SDK error.
 */
bool motor_ctrl_stop(bool brake, uint32_t now_ms);
/** @brief Advance paired ramp/brake deadlines without sleeping.
 * @param[in] now_ms Wrapping milliseconds; called by FSM every control cycle.
 * @return true on success or inactive state; false on output error.
 */
bool motor_ctrl_tick(uint32_t now_ms);
/** @brief Read synchronized authorization flag, not physical STBY voltage.
 * @return true only when initialized, commissioned and armed.
 */
bool motor_ctrl_is_armed(void);
#endif
