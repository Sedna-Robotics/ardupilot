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
/*
  em-trak / SRT AIS transceiver extras (AIS_TYPE 2), ported from balena-warden's
  interface-ais:

  - $HCHDT heading out to the transceiver at 2 Hz, from the AHRS
  - health polled with the transceiver's proprietary $PSMT queries
  - ALR alarms and TXT text from the transceiver as STATUSTEXT
  - AIS_TRANSCEIVER_STATUS (Sedna dialect, id 12117) every 10 s

  The $PSMT protocol is not documented by em-trak; it was worked out on
  warden-8's unit (application 140200.01.16.00):

    request  $PSMT,0,0,0,1,<command>,<seq>*hh
    reply    $PSMT,255,<command>,<n>,<value>*hh    (256 = error)

  appver/bootver print the version as a plain text line (no checksum) just
  before the reply; a version is only taken when two reads in a row agree.
 */
#pragma once

#include "AP_AIS_config.h"

#if AP_AIS_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS_MAVLink.h>

#define AP_AIS_SRT_LINE_SIZE 96
#define AP_AIS_SRT_MAX_ALARMS 8
#define AP_AIS_SRT_VERSION_SIZE 24

class AP_AIS_SRT
{
public:
    void init(AP_HAL::UARTDriver *uart) { _uart = uart; }

    // periodic work: queries, heading out, alarm expiry; called from AP_AIS::update
    void update(uint32_t now_ms);

    // a complete line from the transceiver that is not a !AIVDM/!AIVDO sentence
    void handle_line(const char *line, uint32_t now_ms);

    // AIS_TRANSCEIVER_STATUS on this channel, at most every 10 s per channel
    void send(mavlink_channel_t chan);

    // the transceiver has answered at least once since boot
    bool seen() const { return _last_reply_ms != 0; }

    // own MMSI learned from !AIVDO, used when the unit has not answered get_mmsi
    void set_own_mmsi(uint32_t mmsi) { if (_mmsi == 0) { _mmsi = mmsi; } }

private:
    enum class Command : uint8_t {
        VSWR, VIN, VOK, LEDS, TXMODE,          // fast: every 10 s
        APPVER, BOOTVER, MMSI, GNSSMODE,       // slow: at start, every 10 min, retried until answered
        COUNT
    };
    static const char *command_name(Command c);
    static bool parse_command(const char *name, Command &c);

    void enqueue(Command c);
    void enqueue_fast_and_missing();
    bool slow_missing(Command c) const;
    void send_query(Command c);
    void send_heading(uint32_t now_ms);
    void handle_psmt(char *fields[], uint8_t nfields, uint32_t now_ms);
    void handle_alr(char *fields[], uint8_t nfields, uint32_t now_ms);
    void handle_txt(char *fields[], uint8_t nfields, uint32_t now_ms);
    void handle_version(Command c, uint32_t now_ms);
    void expire_alarms(uint32_t now_ms);

    AP_HAL::UARTDriver *_uart;

    // query queue (one query per _QUERY_SPACING)
    uint16_t _queue_mask;            // bit per Command
    uint32_t _next_query_ms;
    uint32_t _last_fast_ms;
    uint32_t _last_slow_ms;
    bool _started;
    uint16_t _seq;

    uint32_t _last_heading_ms;
    uint32_t _last_reply_ms;
    uint32_t _last_send_ms[MAVLINK_COMM_NUM_BUFFERS];

    // values from the unit; UINT*_MAX until known
    uint32_t _mmsi;
    uint16_t _supply_mv = UINT16_MAX;
    uint16_t _vswr_x10 = UINT16_MAX;
    uint8_t _supply_ok = UINT8_MAX;
    uint8_t _led_state = UINT8_MAX;
    uint8_t _tx_mode = UINT8_MAX;
    uint8_t _gnss_mode = UINT8_MAX;
    char _app_version[AP_AIS_SRT_VERSION_SIZE];
    char _boot_version[AP_AIS_SRT_VERSION_SIZE];

    // version text line printed just before an appver/bootver reply
    char _text_line[AP_AIS_SRT_VERSION_SIZE];
    uint32_t _text_line_ms;
    // last unconfirmed version read, per command (two matching reads confirm)
    char _version_candidate[2][AP_AIS_SRT_VERSION_SIZE];

    struct Alarm {
        uint16_t id;
        bool active;
        uint32_t last_seen_ms;
    } _alarms[AP_AIS_SRT_MAX_ALARMS];

    // last TXT reported, to suppress repeats (e.g. "DSC Stop")
    uint32_t _last_txt_hash;
    uint32_t _last_txt_ms;
};

#endif  // AP_AIS_ENABLED
