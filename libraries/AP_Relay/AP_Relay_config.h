#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#ifndef AP_RELAY_ENABLED
#define AP_RELAY_ENABLED 1
#endif

// relays can run a duty cycle (Sedna: MAV_CMD_DO_SET_RELAY param2=2),
// reported in the Sedna RELAY_MODE_STATUS message
#ifndef AP_RELAY_DUTY_CYCLE_ENABLED
#define AP_RELAY_DUTY_CYCLE_ENABLED AP_RELAY_ENABLED && !defined(HAL_BUILD_AP_PERIPH)
#endif

#define AP_RELAY_DRONECAN_ENABLED AP_RELAY_ENABLED && HAL_ENABLE_DRONECAN_DRIVERS && !defined(HAL_BUILD_AP_PERIPH)
