#pragma once

#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_SerialManager/AP_SerialManager_config.h>
#include <GCS_MAVLink/GCS_config.h>

#ifndef AP_ROCKBLOCK_ENABLED
#define AP_ROCKBLOCK_ENABLED (HAL_PROGRAM_SIZE_LIMIT_KB > 1024 && HAL_GCS_ENABLED && HAL_HIGH_LATENCY2_ENABLED && AP_SERIALMANAGER_REGISTER_ENABLED)
#endif

// serial manager index of the virtual MAVLink High Latency port this
// driver registers (SCR_SDEV ports use 61..63, CAN ports 41..53)
#ifndef AP_SERIALMANAGER_RCK_PORT
#define AP_SERIALMANAGER_RCK_PORT 81
#endif
