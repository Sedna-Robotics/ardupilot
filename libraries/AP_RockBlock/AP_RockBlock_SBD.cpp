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

#include "AP_RockBlock_SBD.h"

#include <AP_HAL/AP_HAL.h>
#include <string.h>
#include <stdio.h>

// consecutive failed AT transactions before the modem is re-probed
static constexpr uint8_t MAX_CONSECUTIVE_FAILURES = 3;
// after SBDRB's checksum, wait this long for the trailing OK
static constexpr uint32_t BINARY_TRAILER_TIMEOUT_MS = 1000;
// attempts at reading one MT message back from the modem
static constexpr uint8_t MT_READ_ATTEMPTS = 3;
// bound the work done per update() call
static constexpr uint16_t MAX_BYTES_PER_UPDATE = 256;
// consecutive failed sessions before the modem is re-probed and re-configured
static constexpr uint8_t MAX_FAILED_SESSIONS = 3;

void AP_RockBlock_SBD::init(AP_HAL::UARTDriver *uart)
{
    _uart = uart;
    _state = State::UNPROBED;
    _step = Step::NONE;
    _wait = Wait::NOTHING;
    _echo_off = false;
    _imei[0] = 0;
}

int8_t AP_RockBlock_SBD::signal_quality(uint32_t now_ms) const
{
    if (_signal < 0 || now_ms - _signal_ms > SIGNAL_STALE_MS) {
        return -1;
    }
    return _signal;
}

void AP_RockBlock_SBD::drain_input()
{
    // throw away anything left over from an earlier transaction so a late
    // reply can never be taken for the answer to the next command
    uint8_t buf[64];
    for (uint8_t i = 0; i < 8; i++) {
        const ssize_t n = _uart->read(buf, sizeof(buf));
        if (n <= 0) {
            break;
        }
    }
    _line_len = 0;
    _line_overflow = false;
}

void AP_RockBlock_SBD::send_cmd(const char *cmd, Step step, Wait wait, uint32_t timeout_ms, uint32_t now_ms)
{
    drain_input();
    _step = step;
    _wait = wait;
    _step_start_ms = now_ms;
    _step_timeout_ms = timeout_ms;
    _step_got_value = false;
    _wb_status = -1;
    const size_t len = strlen(cmd);
    if (_uart->write((const uint8_t *)cmd, len) != len) {
        // short write: let the timeout path handle it so failures are
        // accounted for in one place
        _step_timeout_ms = 0;
    }
}

void AP_RockBlock_SBD::set_ring_alerts(bool enable)
{
    if (enable == _ring_enabled) {
        return;
    }
    _ring_enabled = enable;
    if (!enable) {
        _ring_pending = false;
    }
    if (_state != State::UNPROBED) {
        // apply it with a full re-configuration once nothing is in flight
        _modem_reset = true;
    }
}

bool AP_RockBlock_SBD::start_session(const uint8_t *mo, uint16_t len, uint32_t now_ms)
{
    if (_uart == nullptr || _state != State::IDLE || _step != Step::NONE || _session_active || _resync || _modem_reset) {
        return false;
    }
    if (len > MO_MAX || (len > 0 && mo == nullptr)) {
        return false;
    }
    memset(&_result, 0, sizeof(_result));
    _result.mo_status = -1;
    _result.mt_status = -1;
    _result.failure = Failure::NONE;
    _result_ready = false;
    _session_active = true;
    _session_start_ms = now_ms;
    _mt_read_attempts = 0;
    _state = State::SESSION;

    if (len > 0) {
        memcpy(_mo, mo, len);
        uint16_t sum = 0;
        for (uint16_t i = 0; i < len; i++) {
            sum += mo[i];
        }
        // 2 byte checksum, most significant byte first
        _mo[len] = uint8_t(sum >> 8);
        _mo[len + 1] = uint8_t(sum & 0xFF);
        _mo_len = len;
        char cmd[24];
        snprintf(cmd, sizeof(cmd), "AT+SBDWB=%u\r", unsigned(len));
        send_cmd(cmd, Step::WRITE_MO_CMD, Wait::READY, CMD_TIMEOUT_MS, now_ms);
    } else {
        // make sure nothing stale is sent: an empty MO buffer makes SBDIX
        // a pure mailbox check
        _mo_len = 0;
        send_cmd("AT+SBDD0\r", Step::CLEAR_MO, Wait::OK, CMD_TIMEOUT_MS, now_ms);
    }
    return true;
}

bool AP_RockBlock_SBD::take_result(Result &r)
{
    if (!_result_ready) {
        return false;
    }
    r = _result;
    _result_ready = false;
    return true;
}

void AP_RockBlock_SBD::update(uint32_t now_ms)
{
    if (_uart == nullptr) {
        return;
    }

    // consume input
    for (uint16_t i = 0; i < MAX_BYTES_PER_UPDATE; i++) {
        uint8_t b;
        if (!_uart->read(b)) {
            break;
        }
        _last_rx_ms = now_ms;
        if (!_resync) {
            process_byte(b, now_ms);
        }
    }

    if (_resync) {
        // wait for the tail of an abandoned reply to finish before talking
        // to the modem again, so a late OK can't answer the next command
        if (now_ms - _last_rx_ms < RESYNC_QUIET_MS && now_ms - _resync_start_ms < RESYNC_MAX_MS) {
            return;
        }
        _resync = false;
        _line_len = 0;
        _line_overflow = false;
        if (_mt_retry_pending) {
            _mt_retry_pending = false;
            // the MT message is still in the modem's MT buffer; turn echo
            // off (in case the modem was reset) and read it again
            send_cmd("ATE0\r", Step::ECHO_OFF, Wait::OK, CMD_TIMEOUT_MS, now_ms);
            return;
        }
    }

    // timeouts
    if (_step != Step::NONE && now_ms - _step_start_ms > _step_timeout_ms) {
        if (_step == Step::READ_MT && _wait == Wait::OK) {
            // the MT payload and its checksum were good; a missing
            // trailing OK does not invalidate it
            step_succeeded(now_ms);
        } else {
            step_failed(now_ms);
        }
    }

    if (_step != Step::NONE || _resync) {
        return;
    }

    if (_modem_reset && !_session_active) {
        // configuration (echo, flow control, ring alerts) reverted to the
        // power-on defaults: configure it again
        _modem_reset = false;
        enter_unprobed(now_ms, true);
    }

    switch (_state) {
    case State::UNPROBED:
        if (_last_probe_ms == 0 || now_ms - _last_probe_ms >= PROBE_INTERVAL_MS) {
            _last_probe_ms = now_ms;
            if (now_ms == 0) {
                // keep "never probed" distinguishable from "probed at t=0"
                _last_probe_ms = 1;
            }
            send_cmd("AT\r", Step::PROBE, Wait::OK, CMD_TIMEOUT_MS, now_ms);
        }
        break;
    case State::IDLE:
        if (_last_signal_ms == 0 || now_ms - _last_signal_ms >= SIGNAL_INTERVAL_MS) {
            _last_signal_ms = now_ms;
            if (now_ms == 0) {
                _last_signal_ms = 1;
            }
            // AT+CSQ measures the signal now (usually within 2 s). AT+CSQF
            // only returns the modem's last cached value, which can show
            // bars long after the sky view is gone.
            send_cmd("AT+CSQ\r", Step::SIGNAL, Wait::OK, SIGNAL_TIMEOUT_MS, now_ms);
        }
        break;
    case State::CONFIG:
    case State::SESSION:
        // driven by step completion; nothing in flight here would be a bug,
        // so recover by re-probing rather than stalling forever
        if (_session_active) {
            finish_session(Failure::SESSION_ERROR, now_ms);
        }
        enter_unprobed(now_ms, false);
        break;
    }
}

void AP_RockBlock_SBD::enter_unprobed(uint32_t now_ms, bool probe_now)
{
    _state = State::UNPROBED;
    _echo_off = false;
    _consecutive_failures = 0;
    _last_probe_ms = probe_now ? 0 : now_ms;
}

void AP_RockBlock_SBD::start_resync(uint32_t now_ms)
{
    _resync = true;
    _resync_start_ms = now_ms;
    _last_rx_ms = now_ms;
}

void AP_RockBlock_SBD::process_byte(uint8_t b, uint32_t now_ms)
{
    if (_wait == Wait::BINARY) {
        process_binary(b, now_ms);
        return;
    }
    if (b == '\r' || b == '\n') {
        if (_line_len > 0 && !_line_overflow) {
            _line[_line_len] = 0;
            process_line(_line, now_ms);
        }
        _line_len = 0;
        _line_overflow = false;
        return;
    }
    if (b < 0x20 || b > 0x7E) {
        // modem replies are printable ASCII; drop noise
        return;
    }
    if (_line_len >= sizeof(_line) - 1) {
        _line_overflow = true;
        return;
    }
    _line[_line_len++] = char(b);
}

static bool all_digits(const char *s, uint8_t &count)
{
    count = 0;
    if (*s == 0) {
        return false;
    }
    for (; *s; s++) {
        if (*s < '0' || *s > '9') {
            return false;
        }
        count++;
    }
    return true;
}

/*
  parse "+SBDIX: <MO status>, <MOMSN>, <MT status>, <MTMSN>, <MT length>, <MT queued>"
 */
bool AP_RockBlock_SBD::parse_sbdix(const char *line)
{
    const char *p = line + strlen("+SBDIX:");
    uint32_t v[6];
    for (uint8_t i = 0; i < 6; i++) {
        while (*p == ' ') {
            p++;
        }
        if (*p < '0' || *p > '9') {
            return false;
        }
        uint32_t n = 0;
        uint8_t digits = 0;
        while (*p >= '0' && *p <= '9') {
            n = n * 10 + uint32_t(*p - '0');
            if (++digits > 6) {
                return false;
            }
            p++;
        }
        v[i] = n;
        while (*p == ' ') {
            p++;
        }
        if (i < 5) {
            if (*p != ',') {
                return false;
            }
            p++;
        }
    }
    if (*p != 0) {
        return false;
    }
    // v[4] (MT length) is not checked: the authoritative length is the one
    // SBDRB reports, and the MO result must not be lost over it
    if (v[0] > 255 || v[1] > 65535 || v[2] > 2 || v[3] > 65535 || v[5] > 65535) {
        return false;
    }
    _result.mo_status = int16_t(v[0]);
    _result.momsn = uint16_t(v[1]);
    _result.mt_status = int16_t(v[2]);
    _result.mtmsn = uint16_t(v[3]);
    _result.mt_queued = uint16_t(v[5]);
    // v[4] is the MT length; the authoritative length comes from SBDRB
    return true;
}

bool AP_RockBlock_SBD::parse_csq(const char *line)
{
    const char *p = line + strlen("+CSQ:");
    while (*p == ' ') {
        p++;
    }
    if (p[0] < '0' || p[0] > '5' || p[1] != 0) {
        return false;
    }
    _signal = int8_t(p[0] - '0');
    return true;
}

bool AP_RockBlock_SBD::parse_imei(const char *line)
{
    uint8_t n;
    if (!all_digits(line, n) || n != 15) {
        return false;
    }
    memcpy(_imei, line, 15);
    _imei[15] = 0;
    return true;
}

void AP_RockBlock_SBD::process_line(const char *line, uint32_t now_ms)
{
    if (strcmp(line, "SBDRING") == 0) {
        // ring alert: the gateway holds an MT message for us. Unsolicited,
        // so it can arrive at any time, including between transactions.
        if (_ring_enabled) {
            _ring_pending = true;
            if (_rings_seen < UINT16_MAX) {
                _rings_seen++;
            }
        }
        return;
    }
    if (_step == Step::NONE) {
        // unsolicited noise; nothing is waiting for it
        return;
    }
    if (strncmp(line, "AT", 2) == 0) {
        // command echo: normal until ATE0; after that it means the modem
        // was reset (e.g. a brown-out while transmitting) and has lost its
        // configuration
        if (_echo_off) {
            _modem_reset = true;
        }
        return;
    }
    if (strcmp(line, "OK") == 0) {
        if (_wait == Wait::OK) {
            step_succeeded(now_ms);
        } else {
            // e.g. OK instead of READY: the command was not what we think
            step_failed(now_ms);
        }
        return;
    }
    if (strcmp(line, "ERROR") == 0) {
        step_failed(now_ms);
        return;
    }

    switch (_step) {
    case Step::WRITE_MO_CMD:
        if (strcmp(line, "READY") == 0) {
            // send payload + checksum
            const uint16_t n = _mo_len + 2;
            if (_uart->write(_mo, n) != n) {
                step_failed(now_ms);
                return;
            }
            _step = Step::WRITE_MO_DATA;
            _wait = Wait::OK;
            _step_start_ms = now_ms;
            _step_timeout_ms = CMD_TIMEOUT_MS + (uint32_t(n) * 10000U) / 19200U;
            return;
        }
        // a status digit before READY means the size was refused
        step_failed(now_ms);
        return;
    case Step::WRITE_MO_DATA:
    case Step::CLEAR_MO:
    case Step::CLEAR_BOTH: {
        uint8_t n;
        if (all_digits(line, n) && n == 1) {
            _wb_status = int16_t(line[0] - '0');
            _step_got_value = true;
        }
        return;
    }
    case Step::SBDIX:
        if (strncmp(line, "+SBDIX:", 7) == 0) {
            _step_got_value = parse_sbdix(line);
        }
        return;
    case Step::SIGNAL:
        if (strncmp(line, "+CSQ:", 5) == 0 && parse_csq(line)) {
            _signal_ms = now_ms;
            _step_got_value = true;
        }
        return;
    case Step::READ_IMEI:
        if (parse_imei(line)) {
            _step_got_value = true;
        }
        return;
    default:
        return;
    }
}

void AP_RockBlock_SBD::begin_mt_read(uint32_t now_ms)
{
    _mt_read_attempts++;
    _bin_expected = 0;
    _bin_received = 0;
    _bin_sum = 0;
    _bin_rx_csum = 0;
    send_cmd("AT+SBDRB\r", Step::READ_MT, Wait::BINARY, CMD_TIMEOUT_MS, now_ms);
}

void AP_RockBlock_SBD::process_binary(uint8_t b, uint32_t now_ms)
{
    // header: 2 byte big-endian length
    if (_bin_received < 2) {
        _bin_expected = uint16_t((_bin_expected << 8) | b);
        _bin_received++;
        if (_bin_received == 2 && _bin_expected > MT_MAX) {
            // includes the echo case ("AT" = 0x4154)
            step_failed(now_ms);
        }
        return;
    }
    const uint16_t payload_end = 2 + _bin_expected;
    if (_bin_received < payload_end) {
        _result.mt[_bin_received - 2] = b;
        _bin_sum += b;
        _bin_received++;
        return;
    }
    // trailing 2 byte checksum, most significant byte first
    _bin_rx_csum = uint16_t((_bin_rx_csum << 8) | b);
    _bin_received++;
    if (_bin_received == payload_end + 2) {
        if (_bin_rx_csum != _bin_sum) {
            step_failed(now_ms);
            return;
        }
        _result.mt_len = _bin_expected;
        // consume the trailing "OK" in line mode
        _wait = Wait::OK;
        _line_len = 0;
        _line_overflow = false;
        _step_start_ms = now_ms;
        _step_timeout_ms = BINARY_TRAILER_TIMEOUT_MS;
    }
}

void AP_RockBlock_SBD::next_config_step(uint32_t now_ms)
{
    switch (_step) {
    case Step::PROBE:
        if (_contacted) {
            _reprobes++;
        }
        _contacted = true;
        _state = State::CONFIG;
        send_cmd("ATE0\r", Step::ECHO_OFF, Wait::OK, CMD_TIMEOUT_MS, now_ms);
        break;
    case Step::ECHO_OFF:
        // RockBLOCK does not wire RTS/CTS: flow control must be off or the
        // modem will not answer SBD writes
        send_cmd("AT&K0\r", Step::FLOW_OFF, Wait::OK, CMD_TIMEOUT_MS, now_ms);
        break;
    case Step::FLOW_OFF:
        send_cmd(_ring_enabled ? "AT+SBDMTA=1\r" : "AT+SBDMTA=0\r", Step::RING_CFG, Wait::OK, CMD_TIMEOUT_MS, now_ms);
        break;
    case Step::RING_CFG:
        // automatic registration stays off: each SBD registration costs a
        // credit. Ring alerts go to the location of the last registration,
        // every SBDIX session registers (activation, armed reports, replies),
        // and an Iridium spot beam is ~250 miles across: plenty for a boat
        send_cmd("AT+SBDAREG=0\r", Step::AREG_CFG, Wait::OK, CMD_TIMEOUT_MS, now_ms);
        break;
    case Step::AREG_CFG:
        send_cmd("AT+SBDD2\r", Step::CLEAR_BOTH, Wait::OK, CMD_TIMEOUT_MS, now_ms);
        break;
    case Step::CLEAR_BOTH:
        send_cmd("AT+CGSN\r", Step::READ_IMEI, Wait::OK, CMD_TIMEOUT_MS, now_ms);
        break;
    case Step::READ_IMEI:
    default:
        _step = Step::NONE;
        _wait = Wait::NOTHING;
        _state = State::IDLE;
        _last_signal_ms = 0; // read signal straight away
        break;
    }
}

void AP_RockBlock_SBD::step_succeeded(uint32_t now_ms)
{
    const Step step = _step;

    // validate the reply content where the final OK alone is not enough
    bool ok = true;
    switch (step) {
    case Step::WRITE_MO_DATA:
        ok = _step_got_value && _wb_status == 0;
        break;
    case Step::CLEAR_MO:
    case Step::CLEAR_BOTH:
        ok = !_step_got_value || _wb_status == 0;
        break;
    case Step::SBDIX:
        ok = _step_got_value;
        break;
    default:
        break;
    }
    if (!ok) {
        step_failed(now_ms);
        return;
    }

    _consecutive_failures = 0;
    _step = Step::NONE;
    _wait = Wait::NOTHING;
    if (step == Step::ECHO_OFF) {
        _echo_off = true;
    }

    switch (step) {
    case Step::PROBE:
    case Step::ECHO_OFF:
    case Step::FLOW_OFF:
    case Step::RING_CFG:
    case Step::AREG_CFG:
    case Step::CLEAR_BOTH:
    case Step::READ_IMEI:
        if (_state == State::SESSION && step == Step::ECHO_OFF) {
            // echo was turned back off mid-session; retry the MT read
            begin_mt_read(now_ms);
            return;
        }
        _step = step;
        next_config_step(now_ms);
        return;

    case Step::SIGNAL:
    case Step::NONE:
        return;

    case Step::WRITE_MO_CMD:
        // READY is handled in process_line; OK here is impossible
        return;

    case Step::WRITE_MO_DATA:
    case Step::CLEAR_MO:
        // SBDIXA tells the network this session answers a ring alert, so
        // it stops repeating it
        send_cmd(_ring_pending ? "AT+SBDIXA\r" : "AT+SBDIX\r", Step::SBDIX, Wait::OK, SBDIX_TIMEOUT_MS, now_ms);
        return;

    case Step::SBDIX:
        _result.mo_ok = (_result.mo_status >= 0 && _result.mo_status <= 4);
        if (_result.mo_ok) {
            // the session checked the mailbox, which answers any ring alert
            _ring_pending = false;
        }
        if (_result.mt_status == 1) {
            begin_mt_read(now_ms);
            return;
        }
        finish_session(_result.mo_ok ? Failure::NONE : Failure::MO_FAILED, now_ms);
        return;

    case Step::READ_MT:
        finish_session(_result.mo_ok ? Failure::NONE : Failure::MO_FAILED, now_ms);
        return;
    }
}

void AP_RockBlock_SBD::step_failed(uint32_t now_ms)
{
    const Step step = _step;
    _step = Step::NONE;
    _wait = Wait::NOTHING;
    start_resync(now_ms);

    if (_consecutive_failures < 255) {
        _consecutive_failures++;
    }

    switch (step) {
    case Step::PROBE:
    case Step::ECHO_OFF:
    case Step::FLOW_OFF:
    case Step::RING_CFG:
    case Step::AREG_CFG:
    case Step::CLEAR_BOTH:
    case Step::READ_IMEI:
        if (_state == State::SESSION && step == Step::ECHO_OFF) {
            _result.mt_len = 0;
            finish_session(Failure::MT_READ_FAILED, now_ms);
            break;
        }
        // configuration failed: start again from AT after the probe interval
        enter_unprobed(now_ms, false);
        break;

    case Step::SIGNAL:
        _signal = -1;
        break;

    case Step::WRITE_MO_CMD:
    case Step::WRITE_MO_DATA:
    case Step::CLEAR_MO:
        finish_session(Failure::WRITE_FAILED, now_ms);
        break;

    case Step::SBDIX:
        finish_session(now_ms - _step_start_ms > _step_timeout_ms ? Failure::SESSION_TIMEOUT : Failure::SESSION_ERROR, now_ms);
        break;

    case Step::READ_MT:
        _result.mt_len = 0;
        if (_mt_read_attempts < MT_READ_ATTEMPTS) {
            // the MT message stays in the modem's MT buffer, so it can be
            // read again once the rest of this reply has gone by
            _mt_retry_pending = true;
            return;
        }
        finish_session(Failure::MT_READ_FAILED, now_ms);
        break;

    case Step::NONE:
        break;
    }

    if (_consecutive_failures >= MAX_CONSECUTIVE_FAILURES && _state != State::SESSION) {
        enter_unprobed(now_ms, false);
    }
}

void AP_RockBlock_SBD::finish_session(Failure failure, uint32_t now_ms)
{
    _result.failure = failure;
    _result.duration_ms = now_ms - _session_start_ms;
    _state = State::IDLE;
    if (failure == Failure::NONE) {
        _failed_sessions = 0;
    } else if (++_failed_sessions >= MAX_FAILED_SESSIONS) {
        // repeated failures, whatever the cause: configure the modem from
        // scratch. Cheap, and covers a reset that left no other trace (signal
        // polls can keep succeeding with flow control back on).
        _failed_sessions = 0;
        enter_unprobed(now_ms, true);
    }
    _step = Step::NONE;
    _wait = Wait::NOTHING;
    _session_active = false;
    _result_ready = true;
}

#endif // AP_ROCKBLOCK_ENABLED
