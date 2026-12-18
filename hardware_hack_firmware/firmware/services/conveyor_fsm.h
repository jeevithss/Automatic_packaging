/** @file conveyor_fsm.h
 * @brief Portable conveyor policy; one runtime task owns each instance.
 */
#ifndef CONVEYOR_FSM_H
#define CONVEYOR_FSM_H
#include <stdbool.h>
#include <stdint.h>
typedef enum { CON_BOOT_WAIT_WIFI, CON_IDLE, CON_FORWARD, CON_REVERSE,
    CON_CLASSIFYING, CON_SORTING } conveyor_state_t;
typedef enum { CON_DECISION_ERROR, CON_DECISION_ACCEPT, CON_DECISION_REJECT } conveyor_decision_t;
typedef enum { CON_ACTION_NONE, CON_ACTION_FORWARD, CON_ACTION_REVERSE,
    CON_ACTION_BRAKE, CON_ACTION_STOP, CON_ACTION_CLASSIFY, CON_ACTION_ACCEPT,
    CON_ACTION_REJECT, CON_ACTION_NEUTRAL } conveyor_action_t;
typedef struct
{
    conveyor_state_t state;
    conveyor_decision_t decision;
    bool unresolved;
    bool manual_clearance;
    uint32_t since_ms;
    uint32_t duration_ms;
    uint32_t accept_count;
    uint32_t reject_count;
    uint8_t phase;
} conveyor_fsm_t;
typedef struct
{
    uint32_t brake_ms;
    uint32_t settle_ms;
    uint32_t clear_ms;
} conveyor_timing_t;
/** @brief Initialize stopped BOOT_WAIT_WIFI state with zero volatile counters.
 * @param[out] fsm Non-null caller state; NULL ignored.
 */
void conveyor_fsm_init(conveyor_fsm_t *fsm);
/** @brief Invalidate motion and latch uncertain sorting location on interruption.
 * @param[in,out] fsm Caller-owned state; NULL ignored.
 */
void conveyor_fsm_interrupt(conveyor_fsm_t *fsm);
/** @brief Enter IDLE after platform has safely armed and started HTTP.
 * @param[in,out] fsm Non-null initialized state.
 * @return true only from BOOT_WAIT_WIFI; false otherwise.
 */
bool conveyor_fsm_arm(conveyor_fsm_t *fsm);
/** @brief Apply debounced presence; qualified clearance clears unresolved interlock.
 * @param[in,out] fsm Caller state; NULL ignored.
 * @param[in] present Qualified sensor presence.
 */
void conveyor_fsm_presence(conveyor_fsm_t *fsm, bool present);
/** @brief Accept a validated stationary move or stationary classification retry.
 * @param[in,out] fsm Caller state.
 * @param[in] reverse Direction request.
 * @param[in] duration_ms Validated duration, 1..15000 ms.
 * @param[in] present Qualified object presence.
 * @param[in] now_ms Wrapping uint32 milliseconds.
 * @return First actuator action, or NONE on rejection.
 */
conveyor_action_t conveyor_fsm_command(conveyor_fsm_t *fsm, bool reverse,
    uint32_t duration_ms, bool present, uint32_t now_ms);
/** @brief Advance IR and elapsed-time transitions without waiting.
 * @param[in,out] fsm Caller state.
 * @param[in] falling Newly consumed debounced falling edge.
 * @param[in] now_ms Wrapping milliseconds; intervals must be below 2^31 ms.
 * @param[in] timing Positive runtime timing constants; borrowed during call.
 * @return Next single actuator action; NONE when no transition is due.
 */
conveyor_action_t conveyor_fsm_step(conveyor_fsm_t *fsm, bool falling,
    uint32_t now_ms, const conveyor_timing_t *timing);
/** @brief Apply a fresh classification result only while classifying.
 * @param[in,out] fsm Caller state.
 * @param[in] decision ERROR, ACCEPT or REJECT; other values count as error.
 * @param[in] now_ms Wrapping milliseconds.
 * @return Servo sort position or NEUTRAL on error; NONE outside classification.
 */
conveyor_action_t conveyor_fsm_decide(conveyor_fsm_t *fsm,
    conveyor_decision_t decision, uint32_t now_ms);
/** @brief Return public protocol state name.
 * @param[in] state State enum; invalid values return BOOT_WAIT_WIFI.
 * @return Borrowed immutable name.
 */
const char *conveyor_fsm_state_name(conveyor_state_t state);
#endif
