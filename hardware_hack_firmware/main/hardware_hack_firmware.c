/** @file hardware_hack_firmware.c
 * @brief Customer ESP-IDF entry point; starts checked fail-closed platform boot.
 */
#include "boot_platform.h"
#include "wifi_net.h"
#include "sensors.h"
#include "servo_ctrl.h"
#include "conveyor_runtime.h"
#include "http_api.h"

/**
 * @brief Initialize safe outputs without enabling conveyor motion.
 * @pre Invoked once by ESP-IDF after scheduler startup.
 * @post STBY remains LOW on success and failure; no input console is installed.
 */
void app_main(void)
{
    if (!boot_platform_initialize())
    {
        return;
    }
    if (!servo_ctrl_bench_test())
    {
        return;
    }
    if (!sensors_start())
    {
        return;
    }
    if (!http_api_bind())
    {
        return;
    }
    if (!conveyor_runtime_start())
    {
        return;
    }
    if (!wifi_net_start(conveyor_runtime_network))
    {
        return;
    }
    boot_platform_complete();
}
