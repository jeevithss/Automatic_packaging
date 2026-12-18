/** @file conveyor_runtime.h
 * @brief Thread-safe runtime reservation and network interruption boundary.
 */
#ifndef CONVEYOR_RUNTIME_H
#define CONVEYOR_RUNTIME_H
#include "conveyor_fsm.h"
#include "sensors.h"
typedef struct
{
    conveyor_state_t state;
    bool stby;
    bool unresolved;
    uint32_t accept_count;
    uint32_t reject_count;
    sensors_snapshot_t sensors;
} conveyor_status_t;
/** @brief Start one statically allocated FSM task and command queue.
 * @return true on success, false on resource failure or repeated startup.
 * @pre Motor/servo and sensors initialized.
 */
bool conveyor_runtime_start(void);
/** @brief Immediately inhibit bridge and invalidate pending work on network change.
 * @param[in] has_ip Current network readiness.
 * @param[in] ipv4 Network-order IPv4 address, retained for later HTTP startup.
 * @note Event-task safe, independent of blocking classifier.
 */
void conveyor_runtime_network(bool has_ip, uint32_t ipv4);
/** @brief Atomically reserve IDLE and enqueue a move without waiting.
 * @param[in] reverse Reverse request when true.
 * @param[in] duration_ms Valid duration 1..configured maximum milliseconds.
 * @return true on reservation/enqueue success; false if invalid, busy or interlocked.
 */
bool conveyor_runtime_submit(bool reverse, uint32_t duration_ms);
/** @brief Copy coherent status without waiting for classification.
 * @param[out] status Borrowed non-null destination; NULL ignored.
 */
void conveyor_runtime_status(conveyor_status_t *status);
/** @brief Install server/classifier callbacks once before IP readiness.
 * @param[in] server_start Callback returning true when HTTP server ready.
 * @param[in] classify Bounded callback returning validated decision; runs on FSM task.
 * @return true if installed before runtime startup, false for NULL or late call.
 */
bool conveyor_runtime_bind(bool (*server_start)(void), conveyor_decision_t (*classify)(void));
#endif
