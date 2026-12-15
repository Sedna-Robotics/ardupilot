#!/usr/bin/env python3
"""
End-to-end SITL test of AP_RockBlock against a simulated RockBLOCK 9603.

  ./waf configure --board sitl && ./waf rover
  python3 libraries/AP_RockBlock/tests/sitl_rockblock_test.py

Covers: modem bring-up, link-heartbeat failover and hysteresis, MAVLink 1
HIGH_LATENCY2 framing (50 bytes), stale-command discard on the first
session, command execution and COMMAND_ACK reporting, mailbox drain,
failed-session backoff, modem reset (echo back on) during an MT read,
corrupted MT checksum, line noise, and ISBD_LINK_STATUS on normal links.
"""

import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fake_rockblock import FakeRockBlock  # noqa: E402

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil  # noqa: E402
from pymavlink.dialects.v20 import ardupilotmega as mav2  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
BINARY = os.path.join(ROOT, "build", "sitl", "bin", "ardurover")
MODEM_PORT = 15799
SYSID = 1
LINK_COMP = 188

PARAMS = {
    "RCK_ENABLE": 1,
    "RCK_FORCEHL": 2,
    "RCK_PERIOD": 30,      # armed report period
    "RCK_PER_DIS": 0,      # disarmed: no periodic reports
    "RCK_RING": 1,
    "RCK_TIMEOUT": 10,
    "RCK_HOLD": 8,
    "RCK_LNK_COMP": LINK_COMP,
    "SERIAL5_PROTOCOL": 52,
    "SERIAL5_BAUD": 19,
    "RELAY1_FUNCTION": 1,
    "RELAY1_PIN": 13,
    "LOG_DISARMED": 1,
}

failures = []


def check(cond, what):
    print(("PASS " if cond else "FAIL ") + what, flush=True)
    if not cond:
        failures.append(what)


def parse_mo(payload):
    """decode the MAVLink frames in one MO payload"""
    p = mav2.MAVLink(None)
    p.robust_parsing = True
    msgs = p.parse_buffer(payload) or []
    return msgs


def mt_frames(*msgs):
    """encode messages as MAVLink 2 from the GCS (255/190), as the cloud bridge does"""
    p = mav2.MAVLink(None, srcSystem=255, srcComponent=190)
    out = b""
    for m in msgs:
        out += m.pack(p)
    return out


class Gcs:
    """normal link, plus the companion link heartbeat source"""

    def __init__(self):
        self.m = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255, source_component=190)
        self.m.wait_heartbeat(timeout=30)
        self.texts = []
        self.isbd = []
        self.heartbeats = []
        self.link_hb = False
        self._stop = False
        self.lock = threading.Lock()
        self.hb_conn = mavutil.mavlink_connection("tcp:127.0.0.1:5762", source_system=SYSID, source_component=LINK_COMP)
        threading.Thread(target=self._rx, daemon=True).start()
        threading.Thread(target=self._hb, daemon=True).start()

    def _rx(self):
        while not self._stop:
            msg = self.m.recv_match(blocking=True, timeout=0.5)
            if msg is None:
                continue
            t = msg.get_type()
            with self.lock:
                if t == "STATUSTEXT":
                    self.texts.append(msg.text)
                    print("   [text] " + msg.text, flush=True)
                elif t == "ISBD_LINK_STATUS" and msg.get_srcSystem() == SYSID:
                    self.isbd.append(msg)
                elif t == "HEARTBEAT" and msg.get_srcSystem() == SYSID and msg.get_srcComponent() == 1:
                    self.heartbeats.append(msg)

    def _hb(self):
        while not self._stop:
            # GCS heartbeat: makes the normal link "active" so streamed and
            # broadcast messages (ISBD_LINK_STATUS) are sent to it
            self.m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            if self.link_hb:
                self.hb_conn.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                                                mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            # drain so the socket never backs up
            while self.hb_conn.recv_msg() is not None:
                pass
            time.sleep(1.0)

    def text_seen(self, fragment, since=0):
        with self.lock:
            return any(fragment in t for t in self.texts[since:])

    def wait_text(self, fragment, timeout, since=0):
        end = time.time() + timeout
        while time.time() < end:
            if self.text_seen(fragment, since):
                return True
            time.sleep(0.2)
        return False

    def arm(self, armed):
        # force (21196): SITL pre-arm checks are not what this test is about
        self.m.mav.command_long_send(SYSID, 1, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                                     1 if armed else 0, 21196, 0, 0, 0, 0, 0)
        return bool(wait_for(lambda: self.heartbeats and bool(self.heartbeats[-1].base_mode & 128) == armed, 10))

    def set_param(self, name, value):
        self.m.mav.param_set_send(SYSID, 1, name.encode(), float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        time.sleep(0.3)


def wait_for(fn, timeout, step=0.2):
    end = time.time() + timeout
    while time.time() < end:
        v = fn()
        if v:
            return v
        time.sleep(step)
    return None


def main():
    if not os.path.exists(BINARY):
        print("build rover SITL first: " + BINARY)
        return 2
    workdir = tempfile.mkdtemp(prefix="rockblock-sitl-")
    defaults = os.path.join(workdir, "defaults.parm")
    with open(defaults, "w") as f:
        for k, v in PARAMS.items():
            f.write("%s %s\n" % (k, v))

    modem = FakeRockBlock(MODEM_PORT)
    sitl = subprocess.Popen(
        [BINARY, "--model", "rover", "--speedup", "1", "--wipe", "--defaults", os.path.join(ROOT, "Tools", "autotest", "default_params", "rover.parm") + "," + defaults,
         "--serial5=tcpclient:127.0.0.1:%d" % MODEM_PORT],
        cwd=workdir, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    gcs = None
    try:
        time.sleep(2)
        gcs = Gcs()
        gcs.link_hb = True

        # ---- bring-up ----
        check(bool(wait_for(lambda: "AT+CGSN" in modem.commands, 30)), "modem configured (IMEI read)")
        check(not gcs.text_seen("RockBlock: modem IMEI"), "no IMEI info text (status is in ISBD_LINK_STATUS)")
        check(all(c in modem.commands for c in ["AT", "ATE0", "AT&K0", "AT+SBDMTA=1", "AT+SBDAREG=0", "AT+SBDD2", "AT+CGSN"]),
              "configuration command sequence sent")
        st = wait_for(lambda: [m for m in gcs.isbd if m.signal_quality == 4], 20)
        check(bool(st), "ISBD_LINK_STATUS on normal link reports the live signal (4, from AT+CSQ)")
        check("AT+CSQ" in modem.commands and "AT+CSQF" not in modem.commands,
              "signal read with live AT+CSQ, never the cached AT+CSQF")
        check(not [m for m in gcs.isbd if m.signal_quality == modem.cached_signal],
              "cached AT+CSQF value never reported")
        check(bool(st) and st[-1].tx_session_pending == 0, "ISBD_LINK_STATUS: satellite mode off while the link is up")

        # ---- link up: no satellite traffic ----
        time.sleep(15)
        check(modem.sessions == 0, "no sessions while the companion link heartbeat is present")

        # commands queued long ago must not be executed when satellite mode starts
        for mode in (10, 11, 3):
            modem.queue_mt(mt_frames(mav2.MAVLink_set_mode_message(
                SYSID, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode)), ring=False)

        # ---- link lost ----
        t0 = time.time()
        gcs.link_hb = False
        check(gcs.wait_text("link lost, satellite on", 20), "satellite on after RCK_TIMEOUT without link heartbeat")
        dt = time.time() - t0
        check(9 <= dt <= 14, "failover after %.1fs (RCK_TIMEOUT=10)" % dt)
        check(bool(wait_for(lambda: modem.sent_mo, 25)), "first MO delivered")
        mo = modem.sent_mo[0][1]
        msgs = parse_mo(mo)
        check(len(mo) == 50 and mo[0] == 0xFE, "first MO is one MAVLink1 frame of 50 bytes (got %d)" % len(mo))
        check(len(msgs) == 1 and msgs[0].get_type() == "HIGH_LATENCY2", "first MO decodes as HIGH_LATENCY2")
        if msgs:
            hl2 = msgs[0]
            check(abs(hl2.latitude * 1e-7 - (-35.363)) < 0.01, "HL2 latitude is the SITL home")
            check(hl2.heading <= 179, "HL2 heading in deg/2 range")
        check(bool(wait_for(lambda: [m for m in gcs.isbd[-2:] if m.tx_session_pending == 1], 10)),
              "ISBD_LINK_STATUS: satellite mode on")
        check(bool(wait_for(lambda: not modem.gateway_mt, 40)), "all three stale uplinks collected while draining")
        time.sleep(2)
        check(bool(wait_for(lambda: [h for h in gcs.heartbeats[-3:] if h.custom_mode == 0], 5)),
              "vehicle still in MANUAL: no stale mode change executed")

        # ---- disarmed: no periodic reports ----
        time.sleep(8)  # let the drain finish
        s0, c0 = modem.sessions, modem.credits
        time.sleep(70)  # more than twice the armed period
        check(modem.sessions == s0, "disarmed: no sessions without commands (RCK_PER_DIS=0)")
        check(modem.credits == c0, "disarmed: no credits used while idle")

        # ---- ring alert: a command is collected at once and answered with a report ----
        n_mo, ixa0, c0 = len(modem.sent_mo), modem.sbdixa_count, modem.credits
        t0 = time.time()
        modem.queue_mt(mt_frames(
            mav2.MAVLink_command_long_message(SYSID, 1, mavutil.mavlink.MAV_CMD_DO_SET_RELAY, 0, 0, 1, 0, 0, 0, 0, 0),
            mav2.MAVLink_set_mode_message(SYSID, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 4)))
        check(bool(wait_for(lambda: modem.sbdixa_count > ixa0, 15)),
              "ring alert answered with AT+SBDIXA within %.0fs" % (time.time() - t0))
        check(bool(wait_for(lambda: not modem.gateway_mt, 15)), "command collected through the ring alert")
        got = wait_for(lambda: [p for _, p in modem.sent_mo[n_mo:]
                                if any(m.get_type() == "HIGH_LATENCY2" and m.custom1 != 0 for m in parse_mo(p))], 45)
        check(bool(got), "boat replied with a report although disarmed (%.0fs after the command)" % (time.time() - t0))
        if got:
            ms = parse_mo(got[0])
            hl2s = [m for m in ms if m.get_type() == "HIGH_LATENCY2"]
            # one result (SET_MODE has no ack) is folded into HL2: 50 bytes, 1 credit
            check(len(got[0]) == 50 and len(ms) == 1, "reply is HL2 alone, 50 bytes (%d bytes, %d frames)" % (len(got[0]), len(ms)))
            check(bool(hl2s) and hl2s[0].custom1 == 1 and (hl2s[0].custom2 & 0xFF) == 181,
                  "DO_SET_RELAY accepted, folded into HL2 custom1/custom2")
            check(bool(hl2s) and hl2s[0].custom_mode == 4, "report HL2 shows HOLD mode after uplinked SET_MODE")
        check(bool(wait_for(lambda: [h for h in gcs.heartbeats[-3:] if h.custom_mode == 4], 5)),
              "vehicle is in HOLD on the normal link too")
        # 2 commands (63 bytes) = 2 credits; reply HL2 with the result folded in (50 bytes) = 1 credit
        check(modem.credits - c0 <= 3, "two commands + reply cost %d credits" % (modem.credits - c0))
        s0 = modem.sessions
        time.sleep(45)
        check(modem.sessions == s0, "silent again after the reply")

        # ---- ring collection fails (no signal): retried at least once a minute ----
        modem.sbdix_status = [32, 32, 32, 32]
        ixa0 = modem.sbdixa_count
        t0 = time.time()
        modem.queue_mt(mt_frames(mav2.MAVLink_command_long_message(
            SYSID, 1, mavutil.mavlink.MAV_CMD_DO_SET_RELAY, 0, 0, 0, 0, 0, 0, 0, 0)))
        check(bool(wait_for(lambda: not modem.gateway_mt, 260)),
              "ring command collected after 4 failed attempts (%.0fs)" % (time.time() - t0))
        check(time.time() - t0 <= 30 + 60 + 60 + 60 + 30, "ring retries capped at 60 s")
        check(modem.sbdixa_count - ixa0 >= 5, "every retry answers the ring with SBDIXA (%d)" % (modem.sbdixa_count - ixa0))
        time.sleep(25)  # its report

        # ---- several commands: rings drain the queue, then one report ----
        n_mo = len(modem.sent_mo)
        for _ in range(3):
            modem.queue_mt(mt_frames(mav2.MAVLink_command_long_message(
                SYSID, 1, mavutil.mavlink.MAV_CMD_DO_SET_RELAY, 0, 0, 0, 0, 0, 0, 0, 0)))
        check(bool(wait_for(lambda: [m for m in gcs.isbd[-3:] if m.rx_session_pending == 1], 30)),
              "ISBD_LINK_STATUS: commands waiting at the gateway")
        check(bool(wait_for(lambda: not modem.gateway_mt, 60)), "queued commands drained")
        check(bool(wait_for(lambda: len(modem.sent_mo) > n_mo, 40)), "one report after the drain")
        time.sleep(5)
        check(len(modem.sent_mo) == n_mo + 1, "exactly one report for the batch (%d)" % (len(modem.sent_mo) - n_mo))
        if len(modem.sent_mo) > n_mo:
            ms = parse_mo(modem.sent_mo[n_mo][1])
            hl2s = [m for m in ms if m.get_type() == "HIGH_LATENCY2"]
            acks = [m for m in ms if m.get_type() == "COMMAND_ACK"]
            check(len(acks) == 3 and bool(hl2s) and hl2s[0].custom1 == 0,
                  "several results go as COMMAND_ACK frames, none folded (%d acks)" % len(acks))

        # ---- RCK_OPTIONS SeparateAcks: one result still goes as its own frame ----
        gcs.set_param("RCK_OPTIONS", 8)
        n_mo = len(modem.sent_mo)
        modem.queue_mt(mt_frames(mav2.MAVLink_command_long_message(
            SYSID, 1, mavutil.mavlink.MAV_CMD_DO_SET_RELAY, 0, 0, 0, 0, 0, 0, 0, 0)))
        got = wait_for(lambda: modem.sent_mo[n_mo:], 60)
        if got:
            ms = parse_mo(got[0][1])
            check([m.get_type() for m in ms] == ["HIGH_LATENCY2", "COMMAND_ACK"] and ms[0].custom1 == 0,
                  "SeparateAcks: HL2 plus a COMMAND_ACK frame")
        else:
            check(False, "SeparateAcks: report sent")
        gcs.set_param("RCK_OPTIONS", 0)

        # ---- corrupted MT checksum on a ring-triggered read ----
        time.sleep(5)
        modem.corrupt_next_sbdrb = 1
        reads_before = modem.commands.count("AT+SBDRB")
        modem.queue_mt(mt_frames(mav2.MAVLink_command_long_message(
            SYSID, 1, mavutil.mavlink.MAV_CMD_DO_SET_RELAY, 0, 0, 1, 0, 0, 0, 0, 0)))
        check(bool(wait_for(lambda: not modem.gateway_mt, 45)), "MT picked up despite corrupted checksum")
        reads = wait_for(lambda: max(0, modem.commands.count("AT+SBDRB") - reads_before - 1), 15) or 0
        check(reads >= 1, "MT read retried after bad checksum (%d retries)" % reads)
        time.sleep(3)
        check(not gcs.text_seen("uplink message lost"), "MT not lost: the retry read it intact")
        time.sleep(25)  # its report

        # ---- missed ring: RCK_MBOX mailbox check is the backstop ----
        modem.ring_enabled_network = False
        gcs.set_param("RCK_MBOX", 40)
        t0 = time.time()
        modem.queue_mt(mt_frames(mav2.MAVLink_command_long_message(
            SYSID, 1, mavutil.mavlink.MAV_CMD_DO_SET_RELAY, 0, 0, 0, 0, 0, 0, 0, 0)))
        check(bool(wait_for(lambda: not modem.gateway_mt, 70)),
              "missed ring: RCK_MBOX check collected the command after %.0fs" % (time.time() - t0))
        gcs.set_param("RCK_MBOX", 0)
        modem.ring_enabled_network = True
        time.sleep(25)  # its report

        # ---- armed: a report every RCK_PERIOD without any command ----
        check(gcs.arm(True), "armed")
        n_mo = len(modem.sent_mo)
        check(bool(wait_for(lambda: len(modem.sent_mo) >= n_mo + 2, 80)), "armed: periodic reports without commands")
        if len(modem.sent_mo) >= n_mo + 2:
            gap = modem.sent_mo[n_mo + 1][0] - modem.sent_mo[n_mo][0]
            check(25 <= gap <= 40, "armed report interval %.0fs (RCK_PERIOD=30)" % gap)
            check(all(parse_mo(p)[0].get_type() == "HIGH_LATENCY2" for _, p in modem.sent_mo[n_mo:n_mo + 2]),
                  "periodic reports carry HIGH_LATENCY2")

        # ---- modem reset + line noise (armed, so reports keep coming) ----
        k0_before = modem.commands.count("AT&K0")
        mta_before = modem.commands.count("AT+SBDMTA=1")
        modem.reset_modem()
        modem.inject_garbage(b"\x00\xff garbage +SBDIX: 9,9\r\nREADY\r\n")
        n_mo = len(modem.sent_mo)
        check(bool(wait_for(lambda: len(modem.sent_mo) > n_mo, 150)), "sessions continue after modem reset + line noise")
        check(modem.commands.count("AT&K0") > k0_before, "modem re-configured (AT&K0) after its reset")
        check(modem.commands.count("AT+SBDMTA=1") > mta_before, "ring alerts re-enabled after the reset")

        # ---- network failure backoff ----
        modem.sbdix_status = [32, 32]
        idx = len(gcs.texts)
        check(gcs.wait_text("session failed", 45, idx), "failed session reported")
        n_mo = len(modem.sent_mo)
        check(bool(wait_for(lambda: len(modem.sent_mo) > n_mo, 100)), "recovered after failed sessions")

        # ---- modem stops answering: signal reported as unknown (255) ----
        modem.silent = True
        check(bool(wait_for(lambda: [m for m in gcs.isbd[-2:] if m.signal_quality == 255], 40)),
              "ISBD_LINK_STATUS: signal 255 while the modem does not answer")
        modem.silent = False
        check(bool(wait_for(lambda: [m for m in gcs.isbd[-2:] if m.signal_quality != 255], 60)),
              "modem back: signal reported again")
        last = gcs.isbd[-1]
        check(last.successful_sessions > 5 and last.last_heartbeat > 0, "ISBD_LINK_STATUS: session counts and last good session")

        # ---- disarmed again: reports stop ----
        check(gcs.arm(False), "disarmed")
        time.sleep(5)
        s0 = modem.sessions
        time.sleep(45)
        check(modem.sessions == s0, "disarmed: periodic reports stop")

        # ---- link restored: hysteresis ----
        idx = len(gcs.texts)
        t0 = time.time()
        gcs.link_hb = True
        check(gcs.wait_text("link restored, satellite off", 25, idx), "satellite off after link restored")
        dt = time.time() - t0
        check(dt >= 7, "satellite stays on for RCK_HOLD after link returns (%.1fs)" % dt)
        s = modem.sessions
        time.sleep(40)
        check(modem.sessions == s, "no sessions once the link is back")

        # ---- flapping link does not toggle satellite off ----
        gcs.link_hb = False
        check(gcs.wait_text("link lost, satellite on", 20, idx), "satellite on again after second loss")
        idx = len(gcs.texts)
        for on_s, off_s in ((4, 12), (4, 7), (4, 7), (4, 6)):
            # off_s 12: lost again; off_s 6..7: gap > 5 s restarts the hold
            # without being long enough to count as lost
            gcs.link_hb = True
            time.sleep(on_s)
            gcs.link_hb = False
            time.sleep(off_s)
        check(not gcs.text_seen("satellite off", idx), "short link blips do not turn satellite off")
        t0 = time.time()
        gcs.link_hb = True
        check(gcs.wait_text("satellite off", 25, idx), "steady link turns satellite off")
        check(bool(wait_for(lambda: [m for m in gcs.isbd[-2:] if m.tx_session_pending == 0], 10)),
              "ISBD_LINK_STATUS: satellite mode off again")
        check(time.time() - t0 >= 7, "only after RCK_HOLD of steady link")

        print("\n%d failure(s)" % len(failures))
        for f in failures:
            print("  - " + f)
        return 1 if failures else 0
    finally:
        if gcs is not None:
            gcs._stop = True
        sitl.terminate()
        try:
            sitl.wait(10)
        except subprocess.TimeoutExpired:
            sitl.kill()
        modem.stop()
        shutil.rmtree(workdir, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
