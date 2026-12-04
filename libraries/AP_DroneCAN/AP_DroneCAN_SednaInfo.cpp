#include "AP_DroneCAN_SednaInfo.h"

#if AP_DRONECAN_SEDNA_INFO_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <string.h>

HAL_Semaphore AP_DroneCAN_SednaInfo::sem;
AP_DroneCAN_SednaInfo::Esc AP_DroneCAN_SednaInfo::esc;
AP_DroneCAN_SednaInfo::Mppt AP_DroneCAN_SednaInfo::mppt;

static const char *const esc_name_prefixes[] {
    "com.sedna.esc",                    // Sedna AM32 ESC (warden-esc-fw), e.g. "com.sedna.esc.a01#M1"
    "org.ardupilot.MatekL431-SWarden",  // Matek L431 AP_Periph driving a DShot ESC
};

bool AP_DroneCAN_SednaInfo::is_esc_name(const char *name, uint8_t len)
{
    for (const char *prefix : esc_name_prefixes) {
        const size_t n = strlen(prefix);
        if (len >= n && strncmp(name, prefix, n) == 0) {
            return true;
        }
    }
    return false;
}

void AP_DroneCAN_SednaInfo::handle_node_info(uint8_t node_id, const uavcan_protocol_GetNodeInfoResponse &rsp)
{
    const uint8_t name_len = MIN(rsp.name.len, sizeof(esc.name) - 1);
    if (!is_esc_name((const char *)rsp.name.data, name_len)) {
        return;
    }

    WITH_SEMAPHORE(sem);
    esc.valid = true;
    esc.node_id = node_id;
    esc.received_us = AP_HAL::micros64();
    esc.uptime_sec = rsp.status.uptime_sec;
    memcpy(esc.name, rsp.name.data, name_len);
    esc.name[name_len] = '\0';
    esc.hw_major = rsp.hardware_version.major;
    esc.hw_minor = rsp.hardware_version.minor;
    static_assert(sizeof(esc.unique_id) == sizeof(rsp.hardware_version.unique_id), "unique id size");
    memcpy(esc.unique_id, rsp.hardware_version.unique_id, sizeof(esc.unique_id));
    esc.sw_major = rsp.software_version.major;
    esc.sw_minor = rsp.software_version.minor;
    // vcs_commit is only meaningful with optional field flag 1 (VCS_COMMIT)
    esc.vcs_commit = (rsp.software_version.optional_field_flags & 1) ? rsp.software_version.vcs_commit : 0;
}

void AP_DroneCAN_SednaInfo::handle_flex_debug(uint8_t node_id, const dronecan_protocol_FlexDebug &msg)
{
    if (msg.id != AP_DRONECAN_SEDNA_MPPT_FLEXDEBUG_ID) {
        return;
    }

    // keep printable ASCII only: the text ends up in a MAVLink string
    char text[sizeof(mppt.text)];
    uint8_t n = 0;
    for (uint16_t i = 0; i < msg.u8.len && n < sizeof(text) - 1; i++) {
        const uint8_t c = msg.u8.data[i];
        if (c >= 0x20 && c < 0x7f && c != '|') {
            text[n++] = char(c);
        }
    }
    text[n] = '\0';
    if (n == 0) {
        return;
    }

    WITH_SEMAPHORE(sem);
    mppt.valid = true;
    mppt.node_id = node_id;
    memcpy(mppt.text, text, n + 1);
}

bool AP_DroneCAN_SednaInfo::get_node_info(mavlink_uavcan_node_info_t &msg)
{
    WITH_SEMAPHORE(sem);
    if (!esc.valid) {
        return false;
    }

    msg = {};
    msg.time_usec = esc.received_us;
    msg.uptime_sec = esc.uptime_sec + uint32_t((AP_HAL::micros64() - esc.received_us) / 1000000ULL);

    // "<ESC name>|<MPPT text>", cut at the MAVLink char[80] (NUL-terminated
    // only when shorter; msg is zeroed). The MPPT text is only the ESC's when
    // the ESC sent it.
    size_t n = 0;
    const auto append = [&](const char *s) {
        while (*s != '\0' && n < sizeof(msg.name)) {
            msg.name[n++] = *s++;
        }
    };
    append(esc.name);
    if (mppt.valid && mppt.node_id == esc.node_id) {
        append("|");
        append(mppt.text);
    }

    msg.hw_version_major = esc.hw_major;
    msg.hw_version_minor = esc.hw_minor;
    memcpy(msg.hw_unique_id, esc.unique_id, sizeof(msg.hw_unique_id));
    msg.sw_version_major = esc.sw_major;
    msg.sw_version_minor = esc.sw_minor;
    msg.sw_vcs_commit = esc.vcs_commit;
    return true;
}

#endif // AP_DRONECAN_SEDNA_INFO_ENABLED
