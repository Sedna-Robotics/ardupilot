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
  RockBLOCK 9603 Iridium SBD telemetry and command link.

  The driver registers a virtual serial port with protocol MAVLink High
  Latency, so ArduPilot's own GCS code produces HIGH_LATENCY2 and handles
  every command that arrives over the satellite exactly like any other
  link. The driver sits between that port and the modem:

    GCS (HL port) --HIGH_LATENCY2, COMMAND_ACK--> driver --SBD MO--> Iridium
    GCS (HL port) <--MAVLink frames from MT------ driver <--SBD MT-- Iridium

  The modem is on a serial port with SERIALn_PROTOCOL / CAN_Dx_UC_Sy_PRO
  = 52 (RockBLOCK), typically a DroneCAN tunnelled UART on an AP_Periph
  node.

  High latency mode (and so satellite traffic) is enabled when the link
  heartbeat from the companion computer stops for RCK_TIMEOUT, and
  disabled again once it has been back for RCK_HOLD (RCK_FORCEHL=2).
 */
#pragma once

#include "AP_RockBlock_config.h"

#if AP_ROCKBLOCK_ENABLED

#include <AP_Param/AP_Param.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include <AP_HAL/utility/RingBuffer.h>
#include <GCS_MAVLink/GCS_MAVLink.h>
#include "AP_RockBlock_SBD.h"

class AP_RockBlock {
public:
    AP_RockBlock();

    CLASS_NO_COPY(AP_RockBlock);

    static AP_RockBlock *get_singleton() { return _singleton; }

    // register the virtual MAVLink HL port; must run before the GCS sets
    // up its channels (i.e. before init_ardupilot)
    void init_port();

    // find the modem port; run after CAN init
    void init();

    // call at 10Hz or faster
    void update();

    // called for every HEARTBEAT the GCS code handles
    void handle_heartbeat(mavlink_channel_t chan, const mavlink_message_t &msg);

    bool enabled() const { return _enable != 0; }

    static const struct AP_Param::GroupInfo var_info[];

    // unit-test seams
    static uint16_t encode_mavlink1(uint8_t *buf, uint16_t space, uint8_t seq, uint8_t sysid, uint8_t compid,
                                    uint8_t msgid, const uint8_t *payload, uint8_t payload_len);

private:
    static AP_RockBlock *_singleton;

    enum class ForceHL : int8_t {
        GCS_ONLY = 0,   // high latency only via MAV_CMD_CONTROL_HIGH_LATENCY
        ALWAYS = 1,     // always on
        LINK_LOSS = 2,  // on when the companion link heartbeat is lost
    };

    enum class Option : uint16_t {
        NO_ACK_REPORT    = (1U << 0), // don't bring a session forward to report command results
        ACCEPT_FIRST_MT  = (1U << 1), // act on MT messages that were queued before high latency was enabled
        DEBUG            = (1U << 2), // extra status texts
        SEPARATE_ACKS    = (1U << 3), // always send COMMAND_ACK frames, never fold one into HIGH_LATENCY2
    };
    bool option_set(Option o) const { return (uint16_t(_options.get()) & uint16_t(o)) != 0; }

    // parameters
    AP_Int8 _enable;
    AP_Int8 _force_hl;
    AP_Int16 _period_s;
    AP_Int16 _timeout_s;
    AP_Int16 _hold_s;
    AP_Int16 _link_compid;
    AP_Int16 _options;
    AP_Int32 _period_disarmed_s;
    AP_Int8 _ring;
    AP_Int32 _mbox_s;

    // virtual MAVLink High Latency port the GCS code talks to
    class Port : public AP_SerialManager::RegisteredPort {
    public:
        // driver side
        size_t inject(const uint8_t *buffer, size_t size);   // bytes for the GCS to read
        ssize_t collect(uint8_t *buffer, uint16_t count);    // bytes the GCS wrote
    private:
        bool is_initialized() override { return true; }
        bool tx_pending() override { return false; }
        uint32_t txspace() override;
        void _begin(uint32_t b, uint16_t rxS, uint16_t txS) override;
        size_t _write(const uint8_t *buffer, size_t size) override;
        ssize_t _read(uint8_t *buffer, uint16_t count) override;
        uint32_t _available() override;
        void _end() override {}
        void _flush() override {}
        bool _discard_input() override;

        ByteBuffer *readbuffer;
        ByteBuffer *writebuffer;
        HAL_Semaphore sem;
    };
    Port _port;
    bool _port_registered;
    bool _gcs_attached;
    bool _checked_attach;
    uint32_t _last_attach_warn_ms;

    AP_HAL::UARTDriver *_modem_uart;
    AP_RockBlock_SBD _sbd;

    // frames the GCS writes to the HL port
    mavlink_message_t _tx_msg;
    mavlink_status_t _tx_status;
    mavlink_message_t _tx_out;
    mavlink_status_t _tx_out_status;
    void collect_gcs_output(uint32_t now_ms);

    // latest HIGH_LATENCY2 from the GCS code
    mavlink_high_latency2_t _hl2;
    uint8_t _hl2_sysid;
    uint8_t _hl2_compid;
    uint32_t _hl2_ms;   // 0 = none since high latency was enabled

    // command results waiting to go out, oldest first
    static constexpr uint8_t MAX_ACKS = 4;
    struct PendingAck {
        mavlink_command_ack_t ack;
        uint8_t sysid;
        uint8_t compid;
    } _acks[MAX_ACKS];
    uint8_t _num_acks;
    uint8_t _acks_in_flight;    // acks included in the MO being sent
    uint32_t _last_ack_ms;

    // link heartbeat tracking
    uint32_t _link_last_hb_ms;
    uint32_t _link_up_since_ms;
    void update_high_latency_state(uint32_t now_ms);

    // session scheduling
    bool _hl_active;
    uint32_t _hl_enabled_ms;
    bool _first_session_pending;   // the next session is the first since enabling
    bool _discard_stale;           // drop MT until the gateway queue has been emptied once
    uint32_t _next_periodic_ms;    // next telemetry session (if _periodic_pending)
    bool _periodic_pending;
    bool _full_retry;              // the pending telemetry session retries a failed one
    bool _session_ring;            // the running session answers a ring alert
    bool _was_armed;
    uint32_t _last_full_ok_ms;     // last telemetry session that got through
    uint32_t _last_session_ms;     // last session of any kind (for RCK_MBOX)
    uint32_t _next_extra_ms;       // next drain/report session (if _extra_pending)
    bool _extra_pending;
    bool _report_pending;          // uplinked commands were acted on; report results
    bool _session_full;            // the running session carries telemetry
    uint8_t _consecutive_session_failures;
    AP_RockBlock_SBD::Result _result;
    uint32_t _last_session_ok_ms;
    uint16_t _sessions_ok;
    uint16_t _sessions_failed;
    uint16_t _last_mt_queued;
    uint8_t _mo_seq;
    void run_sessions(uint32_t now_ms);
    uint16_t build_mo(uint8_t *buf, uint16_t space, uint32_t now_ms);
    void handle_result(const AP_RockBlock_SBD::Result &r, uint32_t now_ms);
    uint32_t period_ms() const;
    uint32_t report_period_ms() const;
    void reschedule_periodic(uint32_t now_ms);

    // reporting
    uint32_t _last_status_ms;
    char _reported_imei[16];
    void send_link_status(uint32_t now_ms);
#if HAL_LOGGING_ENABLED
    void log_session(const AP_RockBlock_SBD::Result &r, uint16_t mo_len);
#endif
    uint16_t _last_mo_len;
};

namespace AP {
    AP_RockBlock *rockblock();
};

#endif // AP_ROCKBLOCK_ENABLED
