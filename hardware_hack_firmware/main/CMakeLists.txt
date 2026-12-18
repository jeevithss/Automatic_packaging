idf_component_register(
    SRCS "hardware_hack_firmware.c" "../firmware/platforms/esp32/boot_platform.c"
         "../firmware/platforms/esp32/wifi_net.c"
         "../firmware/platforms/esp32/motor_ctrl.c" "../firmware/platforms/esp32/servo_ctrl.c"
         "../firmware/platforms/esp32/http_api.c"
         "../firmware/platforms/esp32/conveyor_runtime.c" "../firmware/services/conveyor_fsm.c"
         "../firmware/platforms/esp32/sensors.c" "../firmware/modules/sensor_logic.c"
    INCLUDE_DIRS "." "../firmware/interfaces" "../firmware/configs" "../firmware/modules" "../firmware/services"
    PRIV_REQUIRES esp_driver_gpio esp_driver_ledc esp_wifi esp_event esp_netif esp_timer nvs_flash esp_http_server esp_http_client json)
