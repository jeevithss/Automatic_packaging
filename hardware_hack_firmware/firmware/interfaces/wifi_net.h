/** @file wifi_net.h
 * @brief Station lifecycle notifications without SDK types.
 */
#ifndef WIFI_NET_H
#define WIFI_NET_H
#include <stdbool.h>
#include <stdint.h>
/** @brief Borrowed event callback; runs on the SDK event task, must not block.
 * @param[in] has_ip True only after DHCP IP acquisition; false on disconnection.
 * @param[in] ipv4 Network-order IPv4 address when has_ip is true, otherwise zero.
 */
typedef void (*wifi_net_notify_t)(bool has_ip, uint32_t ipv4);
/** @brief Start station once, with no blocking wait for association.
 * @param[in] notify Non-null callback retained for application lifetime.
 * @return true when startup succeeds; false for unset credentials, invalid callback,
 * repeated startup or SDK initialization failure. No automatic NVS erase occurs.
 * @pre Safe motor GPIO startup completed. Call once from task context.
 * @post Disconnects synchronously notify the safety consumer before reconnect scheduling.
 */
bool wifi_net_start(wifi_net_notify_t notify);
#endif
