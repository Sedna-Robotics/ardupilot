/*
  Sedna Warden: identify the propulsion ESC and the solar charger (MPPT) it
  reads over VE.Direct, so the GCS can ask for their firmware versions.

  The ESC is the DroneCAN node whose GetNodeInfo name starts with one of the
  ESC name prefixes (the Sedna AM32 ESC "com.sedna.esc..." or the Matek L431
  AP_Periph "org.ardupilot.MatekL431-SWarden"); other nodes on the bus (GPS,
  battery monitor) are ignored. Its node info is captured when the DNA server
  verifies the node.

  The MPPT identity arrives in a FlexDebug message (id
  AP_DRONECAN_SEDNA_MPPT_FLEXDEBUG_ID) that the ESC broadcasts every few
  seconds once it has read it: ASCII "PID=0xA075 FW=164 SER=HQ2209ABCDE",
  the VE.Direct PID, FW (or FWE) and SER# fields.

  Both are reported in one UAVCAN_NODE_INFO, sent on request only
  (MAV_CMD_REQUEST_MESSAGE 311): the ESC's node info, with the name
  "<ESC node name>|<MPPT text>". One message because Vigil's telemetry
  snapshot keeps only the latest message of each type per component.
 */
#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

// FlexDebug id carrying the MPPT identity, sent by the ESC node (AP_Periph
// battery.cpp, warden-esc-fw DroneCAN.c); outside the vendor reservations in
// dronecan/protocol/16371.FlexDebug.uavcan
#define AP_DRONECAN_SEDNA_MPPT_FLEXDEBUG_ID 300

#ifndef AP_DRONECAN_SEDNA_INFO_ENABLED
#define AP_DRONECAN_SEDNA_INFO_ENABLED HAL_ENABLE_DRONECAN_DRIVERS
#endif

#if AP_DRONECAN_SEDNA_INFO_ENABLED

#include <AP_HAL/Semaphores.h>
#include <GCS_MAVLink/GCS_MAVLink.h>
#include <dronecan_msgs.h>

class AP_DroneCAN_SednaInfo {
public:
    // called from the CAN threads
    static void handle_node_info(uint8_t node_id, const uavcan_protocol_GetNodeInfoResponse &rsp);
    static void handle_flex_debug(uint8_t node_id, const dronecan_protocol_FlexDebug &msg);

    // fill a UAVCAN_NODE_INFO for the ESC; false until an ESC has been seen
    static bool get_node_info(mavlink_uavcan_node_info_t &msg);

    // true if a GetNodeInfo name is a Warden propulsion ESC
    static bool is_esc_name(const char *name, uint8_t len);

private:
    static HAL_Semaphore sem;

    static struct Esc {
        bool valid;
        uint8_t node_id;
        uint64_t received_us;
        uint32_t uptime_sec;
        char name[81];
        uint8_t hw_major, hw_minor;
        uint8_t unique_id[16];
        uint8_t sw_major, sw_minor;
        uint32_t vcs_commit;
    } esc;

    static struct Mppt {
        bool valid;
        uint8_t node_id;
        char text[64];
    } mppt;
};

#endif // AP_DRONECAN_SEDNA_INFO_ENABLED
