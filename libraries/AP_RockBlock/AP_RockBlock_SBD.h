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
  Iridium 9603 (RockBLOCK 9603 / Mk2) Short Burst Data AT-command engine.

  Non-blocking: update() is called regularly with the current time and
  drives one AT transaction at a time. It knows nothing about MAVLink;
  the caller hands it a mobile-originated (MO) payload and receives the
  mobile-terminated (MT) payload, if any, in the session result.

  Every wait has a timeout, every buffer is bounded, every reply is
  checked before it is used. Any unexpected reply or timeout aborts the
  transaction; repeated failures make the engine re-probe and
  re-configure the modem (which also covers a modem brown-out reset).
 */
#pragma once

#include <stdint.h>
#include <stddef.h>

namespace AP_HAL {
class UARTDriver;
}

class AP_RockBlock_SBD {
public:
    // Iridium SBD limits for the 9603
    static constexpr uint16_t MO_MAX = 340;
    static constexpr uint16_t MT_MAX = 270;

    enum class Failure : uint8_t {
        NONE = 0,
        NOT_READY,      // modem not configured when the session started
        WRITE_FAILED,   // MO buffer write was rejected or timed out
        SESSION_TIMEOUT,// no +SBDIX reply
        SESSION_ERROR,  // ERROR or unparseable +SBDIX reply
        MO_FAILED,      // +SBDIX MO status >= 5 (no network, blocked, ...)
        MT_READ_FAILED, // MT was received but could not be read back intact
    };

    struct Result {
        bool mo_ok;            // MO accepted by the gateway (status 0..4)
        Failure failure;
        int16_t mo_status;     // -1 when unknown
        uint16_t momsn;
        int16_t mt_status;     // 0 none, 1 received, 2 error, -1 unknown
        uint16_t mtmsn;
        uint16_t mt_queued;    // messages still waiting at the gateway
        uint16_t mt_len;       // bytes in mt[] (0 if none)
        uint32_t duration_ms;
        uint8_t mt[MT_MAX];
    };

    void init(AP_HAL::UARTDriver *uart);

    /*
      ring alerts: with them on (AT+SBDMTA=1) the modem reports "SBDRING"
      when the gateway has an MT message waiting. The network rings the
      location of the last registration, which every SBDIX session makes.
      Changing this re-configures the modem.
     */
    void set_ring_alerts(bool enable);
    // a ring alert arrived and no session has collected the mailbox since
    bool ring_pending() const { return _ring_pending; }
    void clear_ring() { _ring_pending = false; }

    // drive the state machine; now_ms is AP_HAL::millis() (passed in for tests)
    void update(uint32_t now_ms);

    // modem has answered and is configured
    bool ready() const { return _state == State::IDLE; }
    // a session (write MO, SBDIX, read MT) is in progress
    bool busy() const { return _session_active; }

    /*
      start an SBD session. len==0 does a mailbox check with an empty MO
      buffer (no MO credit is used). Returns false if the engine is not
      idle or len is too big; in that case no session is started.
     */
    bool start_session(const uint8_t *mo, uint16_t len, uint32_t now_ms);
    // number of ring alerts seen (for status reporting)
    uint16_t rings_seen() const { return _rings_seen; }

    // fetch the result of the last finished session; returns false if none
    bool take_result(Result &r);

    // latest signal quality 0..5, or -1 if unknown/stale
    int8_t signal_quality(uint32_t now_ms) const;

    // IMEI as reported by AT+CGSN, empty string if not read yet
    const char *imei() const { return _imei; }

    // number of times the modem had to be re-probed after first contact
    uint16_t reprobe_count() const { return _reprobes; }

    // seconds-level timeouts, public for tests
    static constexpr uint32_t CMD_TIMEOUT_MS = 3000;
    static constexpr uint32_t SBDIX_TIMEOUT_MS = 90000;
    static constexpr uint32_t PROBE_INTERVAL_MS = 5000;
    static constexpr uint32_t SIGNAL_INTERVAL_MS = 30000;
    static constexpr uint32_t SIGNAL_STALE_MS = 120000;
    // AT+CSQ answers within ~2 s, but can take longer while the modem is
    // acquiring the network
    static constexpr uint32_t SIGNAL_TIMEOUT_MS = 15000;
    static constexpr uint32_t RESYNC_QUIET_MS = 500;
    static constexpr uint32_t RESYNC_MAX_MS = 3000;

private:
    enum class State : uint8_t {
        UNPROBED,   // waiting to send AT
        CONFIG,     // running the configuration command list
        IDLE,       // configured, nothing in flight (except signal polls)
        SESSION,    // running a session step list
    };

    // the step being executed; each step is one AT transaction
    enum class Step : uint8_t {
        NONE,
        PROBE,          // AT
        ECHO_OFF,       // ATE0
        FLOW_OFF,       // AT&K0
        RING_CFG,       // AT+SBDMTA=0/1
        AREG_CFG,       // AT+SBDAREG=0 (no automatic registration)
        CLEAR_BOTH,     // AT+SBDD2
        READ_IMEI,      // AT+CGSN
        SIGNAL,         // AT+CSQ (live, not the cached AT+CSQF)
        WRITE_MO_CMD,   // AT+SBDWB=n -> READY
        WRITE_MO_DATA,  // <payload><checksum> -> 0 OK
        CLEAR_MO,       // AT+SBDD0
        SBDIX,          // AT+SBDIX, or AT+SBDIXA answering a ring alert
        READ_MT,        // AT+SBDRB (binary reply)
    };

    // what the line parser is waiting for in the current step
    enum class Wait : uint8_t {
        NOTHING,
        OK,             // final OK / ERROR
        READY,          // READY from SBDWB
        BINARY,         // length-prefixed SBDRB reply
    };

    void send_cmd(const char *cmd, Step step, Wait wait, uint32_t timeout_ms, uint32_t now_ms);
    void process_byte(uint8_t b, uint32_t now_ms);
    void process_line(const char *line, uint32_t now_ms);
    void process_binary(uint8_t b, uint32_t now_ms);
    void step_succeeded(uint32_t now_ms);
    void step_failed(uint32_t now_ms);
    void next_config_step(uint32_t now_ms);
    void finish_session(Failure failure, uint32_t now_ms);
    void begin_mt_read(uint32_t now_ms);
    void drain_input();
    void enter_unprobed(uint32_t now_ms, bool probe_now);
    void start_resync(uint32_t now_ms);
    bool parse_sbdix(const char *line);
    bool parse_csq(const char *line);
    bool parse_imei(const char *line);

    AP_HAL::UARTDriver *_uart;
    State _state = State::UNPROBED;
    Step _step = Step::NONE;
    Wait _wait = Wait::NOTHING;
    uint32_t _step_start_ms;
    uint32_t _step_timeout_ms;
    uint32_t _last_probe_ms;
    uint32_t _last_signal_ms;
    uint32_t _signal_ms;
    int8_t _signal = -1;
    uint8_t _consecutive_failures;
    uint8_t _failed_sessions;   // consecutive failed sessions
    bool _contacted;            // modem has answered at least once
    bool _echo_off;             // ATE0 has been acknowledged since the last probe
    bool _modem_reset;          // an echo was seen with echo off: the modem lost its configuration
    // after a failed transaction the rest of the modem's reply may still be
    // arriving: discard input until the line is quiet before the next command
    bool _resync;
    uint32_t _resync_start_ms;
    uint32_t _last_rx_ms;
    bool _mt_retry_pending;     // re-read the MT buffer once resynchronised
    bool _ring_enabled;         // configure ring alerts and automatic registration
    bool _ring_pending;
    uint16_t _rings_seen;
    uint16_t _reprobes;
    bool _step_got_value;       // a value line arrived (status digit, +SBDIX, IMEI, ...)
    int16_t _wb_status;         // SBDWB data status digit

    // line assembly
    char _line[96];
    uint8_t _line_len;
    bool _line_overflow;

    // binary (SBDRB) assembly: 2 byte length + payload + 2 byte checksum
    uint16_t _bin_expected;     // payload length from the header
    uint16_t _bin_received;     // bytes received so far including header
    uint16_t _bin_sum;          // running checksum of the payload
    uint16_t _bin_rx_csum;
    uint8_t _mt_read_attempts;

    // session
    bool _session_active;
    bool _result_ready;
    uint32_t _session_start_ms;
    uint8_t _mo[MO_MAX + 2];
    uint16_t _mo_len;
    Result _result;

    char _imei[16];
};
