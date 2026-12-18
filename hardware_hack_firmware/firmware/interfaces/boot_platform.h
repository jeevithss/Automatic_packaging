/** @file boot_platform.h
 * @brief Platform boot contract; owns no application policy.
 */
#ifndef BOOT_PLATFORM_H
#define BOOT_PLATFORM_H
#include <stdbool.h>
#include <stdint.h>
/**
 * @brief Establish inactive motor outputs, sensor directions and neutral servo PWM.
 * @return true when every attempted GPIO and LEDC initialization succeeds.
 * @return false on initialization failure; STBY is never enabled.
 * @pre Call once from app_main before starting application tasks.
 * @post GPIO15 remains untouched pending commissioning. No Wi-Fi is started.
 * @note Synchronous task-context operation; logs each failing SDK operation.
 */
bool boot_platform_initialize(void);
/** @brief Keep STBY inactive during interim network lifecycle integration.
 * @param[in] has_ip True on IP readiness, false on disconnect.
 * @param[in] ipv4 Network-order address; only diagnostic, never authorizes motion.
 * @pre Safe GPIO initialization succeeded.
 * @post Attempts STBY LOW and logs pending arming dependencies; never enables motors.
 * @note Called synchronously from the SDK event task; does not wait for motion.
 */
void boot_platform_network_changed(bool has_ip, uint32_t ipv4);
/**
 * @brief Report completion after all application startup operations succeed.
 * @pre GPIO, servo, sensors, HTTP binding, FSM and Wi-Fi startup succeeded.
 * @note Logs only; does not authorize STBY or accept console input.
 */
void boot_platform_complete(void);
#endif
