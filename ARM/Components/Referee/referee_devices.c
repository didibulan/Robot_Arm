//
// Created by didib on 2026/9/13.
//
#include "referee_devices.h"
static void referee_devices_daemon_callback(Daemon_Instance_s* daemon_instance)
{

}
static void referee_devices_daemon_reload_callback(Daemon_Instance_s* daemon_instance)
{

}
Daemon_InitConfig_s daemon_config = {
    .timeout_ms = 100,
    .daemon_callback = referee_devices_daemon_callback,
    .daemon_reload_callback = referee_devices_daemon_reload_callback,
};
RefereeInstance_s* referee_instance;
RefereeInitConfig_s referee_init_config = {
    .topic_name = "referee_huart1",
    .uart_handle = &huart1,
    .mode = UART_IDLE_MODE,
    .daemon_config = &daemon_config,
};
