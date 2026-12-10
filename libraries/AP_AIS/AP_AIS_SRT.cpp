/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "AP_AIS_SRT.h"

#if AP_AIS_ENABLED

#include <AP_Vehicle/AP_Vehicle_Type.h>

#if !((AP_AIS_ENABLED == 2) && !APM_BUILD_TYPE(APM_BUILD_Rover))

#include <AP_AHRS/AP_AHRS.h>
#include <AP_Common/AP_Common.h>
#include <AP_Math/AP_Math.h>
#include <AP_RTC/AP_RTC.h>
#include <GCS_MAVLink/GCS.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// AIS_TRANSCEIVER_STATUS, Sedna dialect (Sedna-Robotics/mavlink-messages). Sent
// without generated headers so the mavlink submodule stays upstream.
#define AIS_TRANSCEIVER_STATUS_ID        12117
#define AIS_TRANSCEIVER_STATUS_LEN       86
#define AIS_TRANSCEIVER_STATUS_CRC_EXTRA 225

extern const AP_HAL::HAL& hal;

static constexpr uint32_t QUERY_SPACING_MS = 300;
static constexpr uint32_t FAST_INTERVAL_MS = 10000;
static constexpr uint32_t SLOW_INTERVAL_MS = 600000;
static constexpr uint32_t STATUS_INTERVAL_MS = 10000;
static constexpr uint32_t LINK_TIMEOUT_MS = 30000;
static constexpr uint32_t HEADING_INTERVAL_MS = 500;
// active alarms are repeated every 30 s; one that stops repeating has cleared
static constexpr uint32_t ALARM_EXPIRY_MS = 180000;
static constexpr uint32_t TXT_REPEAT_SUPPRESS_MS = 300000;
static constexpr uint32_t VERSION_LINE_MAX_AGE_MS = 2000;

static const uint16_t FAST_MASK = (1U << uint8_t(0)) | (1U << 1) | (1U << 2) | (1U << 3) | (1U << 4);

const char *AP_AIS_SRT::command_name(Command c)
{
    switch (c) {
    case Command::VSWR:     return "vswr";
    case Command::VIN:      return "vin";
    case Command::VOK:      return "vok";
    case Command::LEDS:     return "get_leds";
    case Command::TXMODE:   return "gettxmode";
    case Command::APPVER:   return "appver";
    case Command::BOOTVER:  return "bootver";
    case Command::MMSI:     return "get_mmsi";
    case Command::GNSSMODE: return "getgnssmode";
    case Command::COUNT:    break;
    }
    return "";
}

bool AP_AIS_SRT::parse_command(const char *name, Command &c)
{
    for (uint8_t i = 0; i < uint8_t(Command::COUNT); i++) {
        if (strcmp(name, command_name(Command(i))) == 0) {
            c = Command(i);
            return true;
        }
    }
    return false;
}

static uint8_t nmea_checksum(const char *body, size_t len)
{
    uint8_t cs = 0;
    for (size_t i = 0; i < len; i++) {
        cs ^= uint8_t(body[i]);
    }
    return cs;
}

// copy a string into a fixed buffer, always terminated
static void copy_str(char *dst, const char *src, size_t size)
{
    const size_t n = strnlen(src, size - 1);
    memcpy(dst, src, n);
    dst[n] = 0;
}

static bool is_version_text(const char *s)
{
    // e.g. 140200.01.16.00: digits with at least two dots, nothing else
    uint8_t dots = 0;
    if (*s < '0' || *s > '9') {
        return false;
    }
    for (; *s; s++) {
        if (*s == '.') {
            dots++;
        } else if (*s < '0' || *s > '9') {
            return false;
        }
    }
    return dots >= 2;
}

void AP_AIS_SRT::enqueue(Command c)
{
    _queue_mask |= (1U << uint8_t(c));
}

bool AP_AIS_SRT::slow_missing(Command c) const
{
    switch (c) {
    case Command::APPVER:   return _app_version[0] == 0;
    case Command::BOOTVER:  return _boot_version[0] == 0;
    case Command::MMSI:     return _mmsi == 0;
    case Command::GNSSMODE: return _gnss_mode == UINT8_MAX;
    default:                return false;
    }
}

void AP_AIS_SRT::enqueue_fast_and_missing()
{
    _queue_mask |= FAST_MASK;
    // slow values not answered yet (the unit may still have been booting) are
    // asked again with every fast poll until they arrive
    for (uint8_t i = uint8_t(Command::APPVER); i < uint8_t(Command::COUNT); i++) {
        if (slow_missing(Command(i))) {
            enqueue(Command(i));
        }
    }
}

void AP_AIS_SRT::send_query(Command c)
{
    char body[48];
    _seq = (_seq + 1) % 10000;
    const int n = hal.util->snprintf(body, sizeof(body), "PSMT,0,0,0,1,%s,%u", command_name(c), unsigned(_seq));
    if (n <= 0 || size_t(n) >= sizeof(body)) {
        return;
    }
    char line[60];
    const int m = hal.util->snprintf(line, sizeof(line), "$%s*%02X\r\n", body, nmea_checksum(body, n));
    if (m > 0 && size_t(m) < sizeof(line) && _uart->txspace() >= size_t(m)) {
        _uart->write((const uint8_t *)line, m);
    }
}

void AP_AIS_SRT::send_heading(uint32_t now_ms)
{
    if (now_ms - _last_heading_ms < HEADING_INTERVAL_MS) {
        return;
    }
    // the heading the vehicle is publishing (VFR_HUD/GLOBAL_POSITION_INT), as
    // interface-ais sent; AHRS health also covers sensors that do not affect yaw
    const AP_AHRS &ahrs = AP::ahrs();
    if (!ahrs.initialised()) {
        return;
    }
    _last_heading_ms = now_ms;
    char body[24];
    const int n = hal.util->snprintf(body, sizeof(body), "HCHDT,%.1f,T", double(wrap_360(ahrs.get_yaw_deg())));
    if (n <= 0 || size_t(n) >= sizeof(body)) {
        return;
    }
    char line[36];
    const int m = hal.util->snprintf(line, sizeof(line), "$%s*%02X\r\n", body, nmea_checksum(body, n));
    if (m > 0 && size_t(m) < sizeof(line) && _uart->txspace() >= size_t(m)) {
        _uart->write((const uint8_t *)line, m);
    }
}

void AP_AIS_SRT::update(uint32_t now_ms)
{
    if (_uart == nullptr) {
        return;
    }
    if (!_started || now_ms - _last_slow_ms >= SLOW_INTERVAL_MS) {
        _started = true;
        _last_slow_ms = now_ms;
        for (uint8_t i = uint8_t(Command::APPVER); i < uint8_t(Command::COUNT); i++) {
            enqueue(Command(i));
        }
    }
    if (now_ms - _last_fast_ms >= FAST_INTERVAL_MS) {
        _last_fast_ms = now_ms;
        enqueue_fast_and_missing();
    }
    if (_queue_mask != 0 && int32_t(now_ms - _next_query_ms) >= 0) {
        for (uint8_t i = 0; i < uint8_t(Command::COUNT); i++) {
            if (_queue_mask & (1U << i)) {
                _queue_mask &= ~(1U << i);
                send_query(Command(i));
                _next_query_ms = now_ms + QUERY_SPACING_MS;
                break;
            }
        }
    }
    send_heading(now_ms);
    expire_alarms(now_ms);
}

void AP_AIS_SRT::handle_line(const char *line, uint32_t now_ms)
{
    const size_t len = strnlen(line, AP_AIS_SRT_LINE_SIZE);
    if (len == 0) {
        return;
    }
    if (line[0] != '$') {
        // free text the unit prints for some commands (version strings)
        if (len < sizeof(_text_line) && is_version_text(line)) {
            copy_str(_text_line, line, sizeof(_text_line));
            _text_line_ms = now_ms;
        }
        return;
    }
    // $<body>*hh, checksum required
    const char *star = (const char *)memchr(line, '*', len);
    if (star == nullptr || size_t(star - line) + 3 > len) {
        return;
    }
    const size_t body_len = star - line - 1;
    const uint8_t given = 16 * char_to_hex(star[1]) + char_to_hex(star[2]);
    if (given != nmea_checksum(line + 1, body_len)) {
        return;
    }
    char buf[AP_AIS_SRT_LINE_SIZE];
    memcpy(buf, line + 1, body_len);
    buf[body_len] = 0;

    // split on commas, keeping empty fields
    char *fields[8];
    uint8_t nfields = 0;
    char *p = buf;
    fields[nfields++] = p;
    while (*p && nfields < ARRAY_SIZE(fields)) {
        if (*p == ',') {
            *p = 0;
            fields[nfields++] = p + 1;
        }
        p++;
    }
    if (strcmp(fields[0], "PSMT") == 0) {
        handle_psmt(fields, nfields, now_ms);
    } else if (strlen(fields[0]) == 5 && strcmp(fields[0] + 2, "ALR") == 0) {
        handle_alr(fields, nfields, now_ms);
    } else if (strlen(fields[0]) == 5 && strcmp(fields[0] + 2, "TXT") == 0) {
        handle_txt(fields, nfields, now_ms);
    }
}

void AP_AIS_SRT::handle_psmt(char *fields[], uint8_t nfields, uint32_t now_ms)
{
    // PSMT,255,<command>,<n>,<value>
    if (nfields < 5 || strcmp(fields[1], "255") != 0) {
        return;
    }
    Command c;
    if (!parse_command(fields[2], c)) {
        return;
    }
    _last_reply_ms = now_ms;
    const long v = strtol(fields[4], nullptr, 10);
    switch (c) {
    case Command::VSWR:     _vswr_x10 = constrain_int32(v, 0, UINT16_MAX - 1); break;
    case Command::VIN:      _supply_mv = constrain_int32(v, 0, UINT16_MAX - 1); break;
    case Command::VOK:      _supply_ok = constrain_int32(v, 0, UINT8_MAX - 1); break;
    case Command::LEDS:     _led_state = constrain_int32(v, 0, UINT8_MAX - 1); break;
    case Command::TXMODE:   _tx_mode = constrain_int32(v, 0, UINT8_MAX - 1); break;
    case Command::GNSSMODE: _gnss_mode = constrain_int32(v, 0, UINT8_MAX - 1); break;
    case Command::MMSI:
        if (v > 0) {
            _mmsi = uint32_t(v);
        }
        break;
    case Command::APPVER:
    case Command::BOOTVER:
        handle_version(c, now_ms);
        break;
    case Command::COUNT:
        break;
    }
}

void AP_AIS_SRT::handle_version(Command c, uint32_t now_ms)
{
    if (_text_line[0] == 0 || now_ms - _text_line_ms > VERSION_LINE_MAX_AGE_MS) {
        return;
    }
    const uint8_t slot = (c == Command::APPVER) ? 0 : 1;
    char *target = (c == Command::APPVER) ? _app_version : _boot_version;
    if (strncmp(_version_candidate[slot], _text_line, AP_AIS_SRT_VERSION_SIZE) != 0) {
        // first read, or it differs from the last one: ask again straight away
        copy_str(_version_candidate[slot], _text_line, AP_AIS_SRT_VERSION_SIZE);
        enqueue(c);
    } else {
        if (strncmp(target, _text_line, AP_AIS_SRT_VERSION_SIZE) != 0) {
            copy_str(target, _text_line, AP_AIS_SRT_VERSION_SIZE);
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "AIS %s %s", slot == 0 ? "firmware" : "bootloader", target);
        }
        _version_candidate[slot][0] = 0;
    }
    _text_line[0] = 0;
}

void AP_AIS_SRT::handle_alr(char *fields[], uint8_t nfields, uint32_t now_ms)
{
    // --ALR,hhmmss.ss,xxx,A,A,c--c  (time, id, condition A=active, ack state, text)
    if (nfields < 6) {
        return;
    }
    const long id = strtol(fields[2], nullptr, 10);
    if (id <= 0 || id > UINT16_MAX) {
        return;
    }
    const bool active = strcmp(fields[3], "A") == 0;
    // the text may itself contain commas: rejoin the remaining fields
    for (uint8_t i = 6; i < nfields; i++) {
        fields[i][-1] = ',';
    }
    const char *text = fields[5];
    if (strncmp(text, "AIS:", 4) == 0) {
        text += 4;
        while (*text == ' ') {
            text++;
        }
    }

    Alarm *slot = nullptr;
    Alarm *free_slot = nullptr;
    for (auto &a : _alarms) {
        if (a.id == id) {
            slot = &a;
            break;
        }
        if (free_slot == nullptr && (a.id == 0 || !a.active)) {
            free_slot = &a;
        }
    }
    if (slot == nullptr) {
        if (!active || free_slot == nullptr) {
            return;  // nothing to track
        }
        slot = free_slot;
        slot->id = id;
        slot->active = false;
    }
    const bool was_active = slot->active;
    slot->active = active;
    slot->last_seen_ms = now_ms;
    if (active && !was_active) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "AIS alarm %03u: %s", unsigned(id), text);
    } else if (was_active && !active) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "AIS alarm %03u cleared: %s", unsigned(id), text);
    }
}

void AP_AIS_SRT::expire_alarms(uint32_t now_ms)
{
    for (auto &a : _alarms) {
        if (a.id != 0 && a.active && now_ms - a.last_seen_ms > ALARM_EXPIRY_MS) {
            a.active = false;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "AIS alarm %03u cleared", unsigned(a.id));
        }
    }
}

void AP_AIS_SRT::handle_txt(char *fields[], uint8_t nfields, uint32_t now_ms)
{
    // --TXT,xx,xx,xx,c--c  (total, number, text id, text)
    if (nfields < 5) {
        return;
    }
    for (uint8_t i = 5; i < nfields; i++) {
        fields[i][-1] = ',';
    }
    // FNV-1a over id and text, to suppress repeats
    uint32_t hash = 2166136261U;
    for (const char *s = fields[3]; *s; s++) {
        hash = (hash ^ uint8_t(*s)) * 16777619U;
    }
    for (const char *s = fields[4]; *s; s++) {
        hash = (hash ^ uint8_t(*s)) * 16777619U;
    }
    if (hash == _last_txt_hash && now_ms - _last_txt_ms < TXT_REPEAT_SUPPRESS_MS) {
        return;
    }
    _last_txt_hash = hash;
    _last_txt_ms = now_ms;
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "AIS: %s", fields[4]);
}

void AP_AIS_SRT::send(mavlink_channel_t chan)
{
    // nothing until the unit has answered: boats with the AIS on the companion
    // computer report it from there, and an empty port must not override that
    if (!seen() || chan >= MAVLINK_COMM_NUM_BUFFERS) {
        return;
    }
    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - _last_send_ms[chan] < STATUS_INTERVAL_MS) {
        return;
    }
    if (comm_get_txspace(chan) < GCS_MAVLINK::packet_overhead_chan(chan) + AIS_TRANSCEIVER_STATUS_LEN) {
        return;
    }
    _last_send_ms[chan] = now_ms;

    uint16_t alarms[AP_AIS_SRT_MAX_ALARMS] {};
    uint8_t count = 0;
    for (const auto &a : _alarms) {
        if (a.id != 0 && a.active && count < AP_AIS_SRT_MAX_ALARMS) {
            alarms[count++] = a.id;
        }
    }

    // MAVLink 2 wire order: fields sorted by type size (see the generated bindings)
    uint8_t buf[AIS_TRANSCEIVER_STATUS_LEN] {};
    uint8_t *p = buf;
    // little-endian, like the generated MAVLink packers on every ArduPilot target
    uint64_t utc_usec = 0;
    const uint64_t time_unix_ms = AP::rtc().get_utc_usec(utc_usec) ? utc_usec / 1000U : 0;
    memcpy(p, &time_unix_ms, 8); p += 8;
    memcpy(p, &_mmsi, 4); p += 4;
    memcpy(p, &_supply_mv, 2); p += 2;
    memcpy(p, &_vswr_x10, 2); p += 2;
    memcpy(p, alarms, sizeof(alarms)); p += sizeof(alarms);
    *p++ = _supply_ok;
    *p++ = _led_state;
    *p++ = _tx_mode;
    *p++ = _gnss_mode;
    *p++ = count;
    *p++ = (now_ms - _last_reply_ms <= LINK_TIMEOUT_MS) ? 1 : 0;
    memcpy(p, _app_version, AP_AIS_SRT_VERSION_SIZE); p += AP_AIS_SRT_VERSION_SIZE;
    memcpy(p, _boot_version, AP_AIS_SRT_VERSION_SIZE);

    _mav_finalize_message_chan_send(chan, AIS_TRANSCEIVER_STATUS_ID, (const char *)buf,
                                    AIS_TRANSCEIVER_STATUS_LEN, AIS_TRANSCEIVER_STATUS_LEN,
                                    AIS_TRANSCEIVER_STATUS_CRC_EXTRA);
}

#endif  // not dummy methods
#endif  // AP_AIS_ENABLED
