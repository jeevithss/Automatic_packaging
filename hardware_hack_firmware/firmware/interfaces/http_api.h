/** @file http_api.h
 * @brief HTTP lifecycle and stationary classification interface.
 */
#ifndef HTTP_API_H
#define HTTP_API_H
#include <stdbool.h>
#include "conveyor_fsm.h"
/** @brief Bind HTTP callbacks to the FSM before runtime startup.
 * @return true on successful binding, false if runtime already started.
 */
bool http_api_bind(void);
/** @brief Start the HTTP server once after IP acquisition.
 * @return true if already running or started; false on allocation/registration failure.
 * @note FSM task context; no motion is enabled by this call.
 */
bool http_api_start(void);
/** @brief POST the specified IR event and validate a bounded response.
 * @return ACCEPT or REJECT only for HTTP 200 valid JSON; ERROR otherwise.
 * @pre IP ready and motors stationary; FSM task is sole caller.
 * @note Synchronous network operation with 3000ms configured socket timeout.
 */
conveyor_decision_t http_api_classify(void);
#endif
