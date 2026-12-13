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

#include "AP_RockBlock_config.h"

#if AP_ROCKBLOCK_ENABLED

#include "AP_RockBlock.h"

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AP_Logger/AP_Logger.h>
#include <GCS_MAVLink/GCS.h>
#include <GCS_MAVLink/include/mavlink/v2.0/checksum.h>

extern const AP_HAL::HAL& hal;

// a gap in the link heartbeat longer than this restarts the RCK_HOLD timer
// (the companion computer sends it at 1Hz)
static constexpr uint32_t LINK_GAP_MS = 5000;
// the link only counts as present if a heartbeat arrived this recently
static constexpr uint32_t LINK_PRESENT_MS = 3000;
// how long to wait for the first HIGH_LATENCY2 after enabling before
// running the first session without one
static constexpr uint32_t FIRST_HL2_WAIT_MS = 10000;
// a HIGH_LATENCY2 older than this is not sent
static constexpr uint32_t HL2_MAX_AGE_MS = 30000;
// mailbox drain interval while the gateway reports queued MT messages
static constexpr uint32_t DRAIN_INTERVAL_MS = 5000;
// after acting on uplinked commands, report the result this much later
static constexpr uint32_t REPORT_DELAY_MS = 15000;
// first retry delay after a failed session; doubles up to RCK_PERIOD
static constexpr uint32_t RETRY_BASE_MS = 30000;
// a command is waiting (ring alert): retry collecting it at least this often.
// Failed sessions cost no credits, and with marginal signal the next
// attempt may get through
static constexpr uint32_t RING_RETRY_MAX_MS = 60000;
// ISBD_LINK_STATUS rate on the normal links
static constexpr uint32_t STATUS_INTERVAL_MS = 5000;
// rate limit for configuration/health warnings
static constexpr uint32_t WARN_INTERVAL_MS = 300000;
// virtual port buffer sizes
static constexpr uint16_t PORT_RX_SIZE = 1024;
static constexpr uint16_t PORT_TX_SIZE = 1024;

const AP_Param::GroupInfo AP_RockBlock::var_info[] = {

    // @Param: ENABLE
    // @DisplayName: RockBLOCK enable
    // @Description: Enable the RockBLOCK 9603 Iridium SBD link. The modem must be on a serial port (or DroneCAN serial port) with protocol 52 (RockBLOCK). The driver adds a virtual MAVLink High Latency port, which uses one MAVLink channel.
    // @Values: 0:Disabled,1:Enabled
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO_FLAGS("ENABLE", 1, AP_RockBlock, _enable, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: FORCEHL
    // @DisplayName: High latency mode control
    // @Description: How satellite (high latency) mode is switched. 0: only by MAV_CMD_CONTROL_HIGH_LATENCY from a GCS. 1: always on. 2: on when the companion computer's link heartbeat (component RCK_LNK_COMP of this system) has been missing for RCK_TIMEOUT, off when it has been back for RCK_HOLD. In mode 2 the link state overrides MAV_CMD_CONTROL_HIGH_LATENCY.
    // @Values: 0:GCS command only,1:Always on,2:On when companion link lost
    // @User: Standard
    AP_GROUPINFO("FORCEHL", 2, AP_RockBlock, _force_hl, int8_t(ForceHL::LINK_LOSS)),

    // @Param: PERIOD
    // @DisplayName: Satellite report period when armed
    // @Description: While in high latency mode and armed, send a HIGH_LATENCY2 report (1 credit) this often. Each report also collects any queued commands. See RCK_PER_DIS for disarmed.
    // @Units: s
    // @Range: 30 3600
    // @User: Standard
    AP_GROUPINFO("PERIOD", 3, AP_RockBlock, _period_s, 600),

    // @Param: TIMEOUT
    // @DisplayName: Link loss timeout
    // @Description: With RCK_FORCEHL=2, enable high latency mode after the companion link heartbeat has been missing this long. Also applies from boot.
    // @Units: s
    // @Range: 10 3600
    // @User: Standard
    AP_GROUPINFO("TIMEOUT", 4, AP_RockBlock, _timeout_s, 60),

    // @Param: HOLD
    // @DisplayName: Link restore hold time
    // @Description: With RCK_FORCEHL=2, disable high latency mode only after the companion link heartbeat has been continuously present (no gap over 5 s) for this long. Prevents flapping on a marginal link.
    // @Units: s
    // @Range: 0 3600
    // @User: Standard
    AP_GROUPINFO("HOLD", 5, AP_RockBlock, _hold_s, 120),

    // @Param: LNK_COMP
    // @DisplayName: Link heartbeat component
    // @Description: Component ID of the companion computer's link heartbeat. It is only sent while the companion computer can reach the cloud. The heartbeat must come from this vehicle's system ID.
    // @Range: 1 255
    // @User: Advanced
    AP_GROUPINFO("LNK_COMP", 6, AP_RockBlock, _link_compid, 188),

    // @Param: OPTIONS
    // @DisplayName: RockBLOCK options
    // @Description: Options. NoAckReport: don't run an extra session to report results after acting on uplinked commands (results then go out with the next periodic report). AcceptFirstMT: act on commands already queued at the gateway when high latency mode is enabled (by default everything collected until the gateway queue is first empty is discarded, as it may have been queued long ago). Debug: extra status texts.
    // @Bitmask: 0:NoAckReport,1:AcceptFirstMT,2:Debug,3:SeparateAcks
    // @User: Advanced
    AP_GROUPINFO("OPTIONS", 7, AP_RockBlock, _options, 0),

    // @Param: PER_DIS
    // @DisplayName: Satellite report period when disarmed
    // @Description: While in high latency mode and disarmed, send a HIGH_LATENCY2 report this often. 0: never; the boat then reports only when satellite mode starts, when it arms, and in reply to uplinked commands (which reach it through ring alerts).
    // @Units: s
    // @Range: 0 86400
    // @User: Standard
    AP_GROUPINFO("PER_DIS", 8, AP_RockBlock, _period_disarmed_s, 0),

    // @Param: RING
    // @DisplayName: Ring alerts
    // @Description: Enable Iridium ring alerts: the network tells the modem when a command is waiting, and the boat collects it at once and replies with a report. Ring alerts are free; without them commands only arrive with reports (or RCK_MBOX checks). The network rings the location of the last session, so they work once the first report has gone out.
    // @Values: 0:Disabled,1:Enabled
    // @User: Standard
    AP_GROUPINFO("RING", 9, AP_RockBlock, _ring, 1),

    // @Param: MBOX
    // @DisplayName: Mailbox check period
    // @Description: While in high latency mode, check for queued commands if no satellite session has run for this long, as a backstop for missed ring alerts. An empty mailbox check costs 1 credit. 0: never.
    // @Units: s
    // @Range: 0 86400
    // @User: Advanced
    AP_GROUPINFO("MBOX", 10, AP_RockBlock, _mbox_s, 0),

    AP_GROUPEND
};

AP_RockBlock *AP_RockBlock::_singleton;

AP_RockBlock::AP_RockBlock()
{
    AP_Param::setup_object_defaults(this, var_info);
    if (_singleton != nullptr) {
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        AP_HAL::panic("Too many AP_RockBlock instances");
#endif
        return;
    }
    _singleton = this;
}

/*
  virtual port
 */
size_t AP_RockBlock::Port::inject(const uint8_t *buffer, size_t size)
{
    WITH_SEMAPHORE(sem);
    return readbuffer != nullptr ? readbuffer->write(buffer, size) : 0;
}

ssize_t AP_RockBlock::Port::collect(uint8_t *buffer, uint16_t count)
{
    WITH_SEMAPHORE(sem);
    return writebuffer != nullptr ? writebuffer->read(buffer, count) : 0;
}

uint32_t AP_RockBlock::Port::txspace()
{
    WITH_SEMAPHORE(sem);
    return writebuffer != nullptr ? writebuffer->space() : 0;
}

void AP_RockBlock::Port::_begin(uint32_t b, uint16_t rxS, uint16_t txS)
{
    WITH_SEMAPHORE(sem);
    if (readbuffer == nullptr) {
        readbuffer = NEW_NOTHROW ByteBuffer(MAX(rxS, PORT_RX_SIZE));
    }
    if (writebuffer == nullptr) {
        writebuffer = NEW_NOTHROW ByteBuffer(MAX(txS, PORT_TX_SIZE));
    }
}

size_t AP_RockBlock::Port::_write(const uint8_t *buffer, size_t size)
{
    WITH_SEMAPHORE(sem);
    return writebuffer != nullptr ? writebuffer->write(buffer, size) : 0;
}

ssize_t AP_RockBlock::Port::_read(uint8_t *buffer, uint16_t count)
{
    WITH_SEMAPHORE(sem);
    return readbuffer != nullptr ? readbuffer->read(buffer, count) : -1;
}

uint32_t AP_RockBlock::Port::_available()
{
    WITH_SEMAPHORE(sem);
    return readbuffer != nullptr ? readbuffer->available() : 0;
}

bool AP_RockBlock::Port::_discard_input()
{
    WITH_SEMAPHORE(sem);
    if (readbuffer != nullptr) {
        readbuffer->clear();
    }
    return true;
}

/*
  register the virtual High Latency port. Runs before the GCS creates its
  channels so a MAVLink backend is attached to it.
 */
void AP_RockBlock::init_port()
{
    if (!enabled() || _port_registered) {
        return;
    }
    _port.state.idx = AP_SERIALMANAGER_RCK_PORT;
    _port.state.protocol.set(int8_t(AP_SerialManager::SerialProtocol_MAVLinkHL));
    _port.state.baud.set(115);
    _port.begin(115200, PORT_RX_SIZE, PORT_TX_SIZE);
    AP::serialmanager().register_port(&_port);
    _port_registered = true;
}

void AP_RockBlock::init()
{
    if (!enabled()) {
        return;
    }
    const uint32_t now_ms = AP_HAL::millis();
    // treat boot as the last time the link was seen so a dead companion
    // computer enables satellite mode RCK_TIMEOUT after boot
    _link_last_hb_ms = now_ms;
    _last_attach_warn_ms = now_ms;

    _modem_uart = AP::serialmanager().find_serial(AP_SerialManager::SerialProtocol_RockBlock, 0);
    if (_modem_uart == nullptr) {
        return;
    }
    const uint32_t baud = AP::serialmanager().find_baudrate(AP_SerialManager::SerialProtocol_RockBlock, 0);
    _modem_uart->begin(baud != 0 ? baud : 19200, 512, 512);
    _sbd.init(_modem_uart);
}

uint32_t AP_RockBlock::period_ms() const
{
    return uint32_t(constrain_int16(_period_s.get(), 30, 3600)) * 1000U;
}

// report period for the current arming state; 0 = no periodic reports
uint32_t AP_RockBlock::report_period_ms() const
{
    if (hal.util->get_soft_armed()) {
        return period_ms();
    }
    return uint32_t(constrain_int32(_period_disarmed_s.get(), 0, 86400)) * 1000U;
}

/*
  schedule the next periodic report from the last good one (or now), for
  the current arming state
 */
void AP_RockBlock::reschedule_periodic(uint32_t now_ms)
{
    const uint32_t p = report_period_ms();
    if (p == 0) {
        _periodic_pending = false;
        return;
    }
    _next_periodic_ms = (_last_full_ok_ms != 0 ? _last_full_ok_ms : now_ms) + p;
    _periodic_pending = true;
}

void AP_RockBlock::handle_heartbeat(mavlink_channel_t chan, const mavlink_message_t &msg)
{
    if (!enabled()) {
        return;
    }
    if (msg.sysid != mavlink_system.sysid || msg.compid != uint8_t(_link_compid.get())) {
        return;
    }
    // a heartbeat delivered over the satellite says nothing about the
    // companion link
    GCS_MAVLINK *link = gcs().chan(chan - MAVLINK_COMM_0);
    if (link != nullptr && link->get_uart() == &_port) {
        return;
    }
    const uint32_t now_ms = AP_HAL::millis();
    if (_link_up_since_ms == 0 || now_ms - _link_last_hb_ms > LINK_GAP_MS) {
        _link_up_since_ms = now_ms;
        if (_link_up_since_ms == 0) {
            _link_up_since_ms = 1;
        }
    }
    _link_last_hb_ms = now_ms;
}

void AP_RockBlock::update_high_latency_state(uint32_t now_ms)
{
    GCS &g = gcs();
    switch (ForceHL(_force_hl.get())) {
    case ForceHL::ALWAYS:
        if (!g.get_high_latency_status()) {
            g.enable_high_latency_connections(true);
        }
        break;
    case ForceHL::LINK_LOSS: {
        const uint32_t timeout_ms = uint32_t(constrain_int16(_timeout_s.get(), 10, 3600)) * 1000U;
        const uint32_t hold_ms = uint32_t(constrain_int16(_hold_s.get(), 0, 3600)) * 1000U;
        const bool lost = now_ms - _link_last_hb_ms > timeout_ms;
        const bool hl = g.get_high_latency_status();
        if (_link_up_since_ms != 0 && now_ms - _link_last_hb_ms > LINK_GAP_MS) {
            // a gap: the next heartbeat starts the hold time again
            _link_up_since_ms = 0;
        }
        if (lost) {
            if (!hl) {
                g.enable_high_latency_connections(true);
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RockBlock: link lost, satellite on");
            }
        } else if (hl && _link_up_since_ms != 0 &&
                   now_ms - _link_last_hb_ms <= LINK_PRESENT_MS &&
                   now_ms - _link_up_since_ms >= hold_ms) {
            g.enable_high_latency_connections(false);
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RockBlock: link restored, satellite off");
        }
        break;
    }
    case ForceHL::GCS_ONLY:
    default:
        break;
    }

    const bool hl = g.get_high_latency_status();
    if (hl && !_hl_active) {
        _hl_active = true;
        _hl_enabled_ms = now_ms;
        _hl2_ms = 0;
        _first_session_pending = true;
        _discard_stale = true;
        // one report when satellite mode starts, whatever the arming
        // state: it tells the cloud the boat is now on satellite, and the
        // session registers the modem so ring alerts can reach it
        _next_periodic_ms = now_ms;
        _periodic_pending = true;
        _full_retry = true;
        _was_armed = hal.util->get_soft_armed();
        _extra_pending = false;
        _report_pending = false;
        _consecutive_session_failures = 0;
    } else if (!hl && _hl_active) {
        _hl_active = false;
        _extra_pending = false;
        _report_pending = false;
    }
}

/*
  pull what the GCS code wrote to the High Latency port and keep the
  latest HIGH_LATENCY2 and recent COMMAND_ACKs
 */
void AP_RockBlock::collect_gcs_output(uint32_t now_ms)
{
    uint8_t buf[128];
    for (uint8_t loops = 0; loops < 2; loops++) {
        const ssize_t n = _port.collect(buf, sizeof(buf));
        if (n <= 0) {
            break;
        }
        for (ssize_t i = 0; i < n; i++) {
            if (mavlink_frame_char_buffer(&_tx_msg, &_tx_status, buf[i], &_tx_out, &_tx_out_status) != MAVLINK_FRAMING_OK) {
                continue;
            }
            switch (_tx_out.msgid) {
            case MAVLINK_MSG_ID_HIGH_LATENCY2:
                mavlink_msg_high_latency2_decode(&_tx_out, &_hl2);
                _hl2_sysid = _tx_out.sysid;
                _hl2_compid = _tx_out.compid;
                _hl2_ms = now_ms;
                if (_hl2_ms == 0) {
                    _hl2_ms = 1;
                }
                break;
            case MAVLINK_MSG_ID_COMMAND_ACK: {
                // only the autopilot's own results: the routing code also
                // forwards other components' acks addressed to a GCS seen
                // on this link, and those would crowd out the real ones
                if (_tx_out.sysid != mavlink_system.sysid || _tx_out.compid != mavlink_system.compid) {
                    break;
                }
                if (_num_acks >= MAX_ACKS) {
                    // drop the oldest
                    memmove(&_acks[0], &_acks[1], sizeof(_acks[0]) * (MAX_ACKS - 1));
                    _num_acks--;
                    if (_acks_in_flight > 0) {
                        _acks_in_flight--;
                    }
                }
                PendingAck &a = _acks[_num_acks++];
                mavlink_msg_command_ack_decode(&_tx_out, &a.ack);
                a.sysid = _tx_out.sysid;
                a.compid = _tx_out.compid;
                break;
            }
            default:
                break;
            }
        }
    }
}

/*
  frame a MAVLink 1 message. MAVLink 1 keeps HIGH_LATENCY2 at exactly 50
  bytes, i.e. one Iridium credit. Returns the frame length, 0 if it does
  not fit or msgid is not a MAVLink 1 id.
 */
uint16_t AP_RockBlock::encode_mavlink1(uint8_t *buf, uint16_t space, uint8_t seq, uint8_t sysid, uint8_t compid,
                                       uint8_t msgid, const uint8_t *payload, uint8_t payload_len)
{
    const mavlink_msg_entry_t *entry = mavlink_get_msg_entry(msgid);
    if (entry == nullptr) {
        return 0;
    }
    const uint16_t frame_len = uint16_t(MAVLINK_CORE_HEADER_MAVLINK1_LEN + 1 + payload_len + MAVLINK_NUM_CHECKSUM_BYTES);
    if (frame_len > space) {
        return 0;
    }
    buf[0] = MAVLINK_STX_MAVLINK1;
    buf[1] = payload_len;
    buf[2] = seq;
    buf[3] = sysid;
    buf[4] = compid;
    buf[5] = msgid;
    memcpy(&buf[6], payload, payload_len);
    uint16_t crc = crc_calculate(&buf[1], uint16_t(5 + payload_len));
    crc_accumulate(entry->crc_extra, &crc);
    buf[6 + payload_len] = uint8_t(crc & 0xFF);
    buf[7 + payload_len] = uint8_t(crc >> 8);
    return frame_len;
}

uint16_t AP_RockBlock::build_mo(uint8_t *buf, uint16_t space, uint32_t now_ms)
{
    uint16_t len = 0;
    _acks_in_flight = 0;
    const bool have_hl2 = _hl2_ms != 0 && now_ms - _hl2_ms <= HL2_MAX_AGE_MS;
    if (have_hl2) {
        mavlink_high_latency2_t hl2 = _hl2;
        // One command result rides in HIGH_LATENCY2's spare custom fields,
        // so the report stays at 50 bytes (1 credit) instead of 61 (2):
        //   custom1 = MAV_RESULT + 1 (0 = no result folded in)
        //   custom2 = low byte of the MAV_CMD
        // The iridium bridge knows which command it uplinked and turns
        // these back into a COMMAND_ACK. Several results go as frames.
        if (_num_acks == 1 && !option_set(Option::SEPARATE_ACKS) &&
            _acks[0].sysid == _hl2_sysid && _acks[0].compid == _hl2_compid &&
            _acks[0].ack.result < 127) {
            hl2.custom1 = int8_t(_acks[0].ack.result + 1);
            hl2.custom2 = int8_t(uint8_t(_acks[0].ack.command & 0xFF));
            _acks_in_flight = 1;
        }
        len += encode_mavlink1(&buf[len], space - len, _mo_seq++, _hl2_sysid, _hl2_compid,
                               MAVLINK_MSG_ID_HIGH_LATENCY2, (const uint8_t *)&hl2,
                               MAVLINK_MSG_ID_HIGH_LATENCY2_LEN);
        if (_acks_in_flight == 1) {
            return len;
        }
    }
    for (uint8_t i = 0; i < _num_acks; i++) {
        // MAVLink 1 COMMAND_ACK is command + result (the first 3 bytes)
        const uint16_t n = encode_mavlink1(&buf[len], space - len, _mo_seq++, _acks[i].sysid, _acks[i].compid,
                                           MAVLINK_MSG_ID_COMMAND_ACK, (const uint8_t *)&_acks[i].ack,
                                           MAVLINK_MSG_ID_COMMAND_ACK_MIN_LEN);
        if (n == 0) {
            break;
        }
        len += n;
        _acks_in_flight++;
    }
    return len;
}

void AP_RockBlock::run_sessions(uint32_t now_ms)
{
    if (_sbd.take_result(_result)) {
        handle_result(_result, now_ms);
    }

    if (!_hl_active) {
        // the normal link is up: anything queued at the gateway is stale
        // and is collected (and discarded) when satellite mode next starts
        _sbd.clear_ring();
        return;
    }

    // arming changes the report period (by default: none when disarmed)
    const bool armed = hal.util->get_soft_armed();
    if (armed != _was_armed) {
        _was_armed = armed;
        if (!_full_retry) {
            reschedule_periodic(now_ms);
        }
    }

    if (!_gcs_attached || _sbd.busy() || !_sbd.ready()) {
        return;
    }

    const bool periodic_due = _periodic_pending && int32_t(now_ms - _next_periodic_ms) >= 0;
    const bool extra_due = _extra_pending && int32_t(now_ms - _next_extra_ms) >= 0;
    // a ring alert: a command is waiting at the gateway; collect it now,
    // unless a failed attempt put it on the backoff schedule
    const bool ring_due = _ring.get() != 0 && _sbd.ring_pending() &&
                          (!_extra_pending || int32_t(now_ms - _next_extra_ms) >= 0);
    const uint32_t mbox_ms = uint32_t(constrain_int32(_mbox_s.get(), 0, 86400)) * 1000U;
    const bool mbox_due = mbox_ms != 0 && now_ms - _last_session_ms >= mbox_ms;
    if (!periodic_due && !extra_due && !ring_due && !mbox_due) {
        return;
    }

    if (_first_session_pending && _hl2_ms == 0 && now_ms - _hl_enabled_ms < FIRST_HL2_WAIT_MS) {
        // give the GCS code a moment to produce the first HIGH_LATENCY2
        return;
    }

    // a periodic session or a result report sends telemetry; otherwise the
    // extra session is a mailbox-only drain (it only collects the queued
    // MT, so no telemetry credit is spent on it). The report waits until
    // the gateway queue is drained so it covers every uplinked command.
    const bool full = periodic_due || (_report_pending && _last_mt_queued == 0);
    uint8_t mo[AP_RockBlock_SBD::MO_MAX];
    const uint16_t len = full ? build_mo(mo, sizeof(mo), now_ms) : 0;
    if (!full) {
        _acks_in_flight = 0;
    }
    if (!_sbd.start_session(mo, len, now_ms)) {
        return;
    }
    _session_full = full;
    _session_ring = ring_due;
    _last_mo_len = len;
    _first_session_pending = false;
    if (option_set(Option::DEBUG)) {
        GCS_SEND_TEXT(MAV_SEVERITY_DEBUG, "RockBlock: session start (%u bytes%s)", unsigned(len), ring_due ? ", ring" : "");
    }
}

void AP_RockBlock::handle_result(const AP_RockBlock_SBD::Result &r, uint32_t now_ms)
{
#if HAL_LOGGING_ENABLED
    log_session(r, _last_mo_len);
#endif

    // MT data is only present if it was read back intact
    bool injected = false;
    if (r.mt_len > 0) {
        if (_discard_stale && !option_set(Option::ACCEPT_FIRST_MT)) {
            // queued at the gateway before this satellite period started
            if (option_set(Option::DEBUG)) {
                GCS_SEND_TEXT(MAV_SEVERITY_DEBUG, "RockBlock: discarded %u stale uplink bytes", unsigned(r.mt_len));
            }
        } else {
            const size_t n = _port.inject(r.mt, r.mt_len);
            injected = n > 0;
            if (n != r.mt_len) {
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RockBlock: uplink overflow (%u/%u)", unsigned(n), unsigned(r.mt_len));
            }
        }
    } else if (r.failure == AP_RockBlock_SBD::Failure::MT_READ_FAILED) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RockBlock: uplink message lost (read failed)");
    }

    // r.mo_ok: the +SBDIX exchange with the gateway completed, so the MO
    // (telemetry and acks) was delivered and the MT queue count is current,
    // even if reading the MT back afterwards failed
    if (r.mo_ok) {
        if (_sessions_ok < UINT16_MAX) {
            _sessions_ok++;
        }
        _last_session_ok_ms = now_ms;
        _last_session_ms = now_ms;
        _consecutive_session_failures = 0;
        _last_mt_queued = r.mt_queued;
        if (r.mt_queued == 0) {
            // everything queued before this satellite period has been
            // collected (and discarded); from now on uplinks are live
            _discard_stale = false;
        }

        // the acks that went out are delivered
        const uint8_t sent = MIN(_acks_in_flight, _num_acks);
        if (sent > 0) {
            memmove(&_acks[0], &_acks[sent], sizeof(_acks[0]) * (_num_acks - sent));
            _num_acks -= sent;
        }
        _acks_in_flight = 0;

        if (_session_full) {
            _last_full_ok_ms = now_ms;
            _full_retry = false;
            reschedule_periodic(now_ms);
            _report_pending = false;
        }
        if (injected && !option_set(Option::NO_ACK_REPORT)) {
            _report_pending = true;
        }

        if (r.mt_queued > 0) {
            _extra_pending = true;
            _next_extra_ms = now_ms + DRAIN_INTERVAL_MS;
        } else if (_report_pending) {
            _extra_pending = true;
            _next_extra_ms = now_ms + REPORT_DELAY_MS;
        } else {
            _extra_pending = false;
        }
        if (option_set(Option::DEBUG)) {
            GCS_SEND_TEXT(MAV_SEVERITY_DEBUG, "RockBlock: session ok momsn=%u mt=%u queued=%u",
                          unsigned(r.momsn), unsigned(r.mt_len), unsigned(r.mt_queued));
        }
        return;
    }

    if (_sessions_failed < UINT16_MAX) {
        _sessions_failed++;
    }
    _acks_in_flight = 0;
    if (_consecutive_session_failures < 255) {
        _consecutive_session_failures++;
    }
    const uint8_t shift = MIN(_consecutive_session_failures - 1, 5);
    const uint32_t backoff_ms = MIN(RETRY_BASE_MS << shift, period_ms());
    _last_session_ms = now_ms;
    if (_session_full) {
        // a report that was due (activation, periodic, reply) is retried
        // whatever the arming state
        _next_periodic_ms = now_ms + backoff_ms;
        _periodic_pending = true;
        _full_retry = true;
    } else if (_session_ring) {
        // a command is waiting at the gateway: keep trying to collect it
        _extra_pending = true;
        _next_extra_ms = now_ms + MIN(backoff_ms, RING_RETRY_MAX_MS);
    } else {
        _extra_pending = true;
        _next_extra_ms = now_ms + backoff_ms;
    }
    if (_consecutive_session_failures == 1 || option_set(Option::DEBUG)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RockBlock: session failed (%u, mo=%d), retry %us",
                      unsigned(r.failure), int(r.mo_status), unsigned(backoff_ms / 1000U));
    }
}

void AP_RockBlock::send_link_status(uint32_t now_ms)
{
    if (now_ms - _last_status_ms < STATUS_INTERVAL_MS) {
        return;
    }
    _last_status_ms = now_ms;
    // The RockBLOCK's status for the GCS (and Vigil's diagnostics), in the
    // standard Iridium message. Field use:
    //   signal_quality      0-5 bars; 255 = unknown (modem not answering)
    //   last_heartbeat      boot time (us) of the last session that got through, 0 = none
    //   tx_session_pending  1 = satellite (high latency) mode is on
    //   rx_session_pending  1 = commands are waiting at the gateway
    //   ring_pending        1 = a ring alert is waiting to be answered
    const int8_t signal = _sbd.ready() || _sbd.busy() ? _sbd.signal_quality(now_ms) : -1;
    mavlink_isbd_link_status_t pkt {};
    pkt.timestamp = AP_HAL::micros64();
    pkt.last_heartbeat = uint64_t(_last_session_ok_ms) * 1000U;
    pkt.failed_sessions = _sessions_failed;
    pkt.successful_sessions = _sessions_ok;
    pkt.signal_quality = uint8_t(signal < 0 ? 255 : signal);
    pkt.ring_pending = uint8_t(_sbd.ring_pending() ? 1 : 0);
    pkt.tx_session_pending = uint8_t(_hl_active ? 1 : 0);
    pkt.rx_session_pending = uint8_t(_last_mt_queued > 0 ? 1 : 0);
    gcs().send_to_active_channels(MAVLINK_MSG_ID_ISBD_LINK_STATUS, (const char *)&pkt);
}

#if HAL_LOGGING_ENABLED
void AP_RockBlock::log_session(const AP_RockBlock_SBD::Result &r, uint16_t mo_len)
{
// @LoggerMessage: RCK
// @Description: RockBLOCK Iridium SBD session
// @Field: TimeUS: Time since system startup
// @Field: Fail: failure reason (0 none, 1 not ready, 2 MO write, 3 session timeout, 4 session error, 5 MO refused by network, 6 MT read)
// @Field: MOSt: +SBDIX MO status (0-4 success, -1 unknown)
// @Field: MOMSN: MO message sequence number
// @Field: MTSt: +SBDIX MT status (0 none, 1 received, 2 error)
// @Field: MTMSN: MT message sequence number
// @Field: MTQ: MT messages still queued at the gateway
// @Field: MOLen: bytes sent
// @Field: MTLen: bytes received
// @Field: Sig: signal quality 0-5 (-1 unknown)
// @Field: Dur: session duration
    AP::logger().WriteStreaming("RCK", "TimeUS,Fail,MOSt,MOMSN,MTSt,MTMSN,MTQ,MOLen,MTLen,Sig,Dur",
                                "s----------", "F----------", "QBhHhHHHHbI",
                                AP_HAL::micros64(),
                                uint8_t(r.failure),
                                r.mo_status,
                                r.momsn,
                                r.mt_status,
                                r.mtmsn,
                                r.mt_queued,
                                mo_len,
                                r.mt_len,
                                _sbd.signal_quality(AP_HAL::millis()),
                                r.duration_ms);
}
#endif

void AP_RockBlock::update()
{
    if (!enabled()) {
        return;
    }
    const uint32_t now_ms = AP_HAL::millis();

    // health / configuration warnings
    if (now_ms - _last_attach_warn_ms >= WARN_INTERVAL_MS || (!_checked_attach && now_ms - _last_attach_warn_ms >= 5000)) {
        _last_attach_warn_ms = now_ms;
        if (!_checked_attach) {
            _checked_attach = true;
            for (uint8_t i = 0; i < gcs().num_gcs(); i++) {
                GCS_MAVLINK *c = gcs().chan(i);
                if (c != nullptr && c->get_uart() == &_port) {
                    _gcs_attached = true;
                }
            }
        }
        if (!_gcs_attached) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "RockBlock: no free MAVLink channel");
        } else if (_modem_uart == nullptr) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "RockBlock: no modem port (protocol 52)");
        } else if (!_sbd.ready() && !_sbd.busy()) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RockBlock: modem not responding");
        }
    }

    collect_gcs_output(now_ms);
    update_high_latency_state(now_ms);

    if (_modem_uart != nullptr) {
        _sbd.set_ring_alerts(_ring.get() != 0);
        _sbd.update(now_ms);
        run_sessions(now_ms);
        if (_sbd.imei()[0] != 0 && strncmp(_reported_imei, _sbd.imei(), sizeof(_reported_imei)) != 0) {
            strncpy(_reported_imei, _sbd.imei(), sizeof(_reported_imei) - 1);
            _reported_imei[sizeof(_reported_imei) - 1] = 0;
            if (option_set(Option::DEBUG)) {
                GCS_SEND_TEXT(MAV_SEVERITY_DEBUG, "RockBlock: modem IMEI %s", _reported_imei);
            }
        }
    }

    send_link_status(now_ms);
}

namespace AP {

AP_RockBlock *rockblock()
{
    return AP_RockBlock::get_singleton();
}

};

#endif // AP_ROCKBLOCK_ENABLED
