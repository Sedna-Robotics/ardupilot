#!/usr/bin/env python3
"""
SITL test of relay duty cycling (Sedna: MAV_CMD_DO_SET_RELAY param2=2) and
RELAY_MODE_STATUS.

  ./waf configure --board sitl && ./waf rover
  python3 libraries/AP_Relay/tests/sitl_relay_duty_test.py
"""

import importlib.util
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
BINARY = os.path.join(ROOT, "build", "sitl", "bin", "ardurover")
SYSID = 1
PARAMS = {
    "RELAY1_FUNCTION": 1, "RELAY1_PIN": 13,
    "RELAY2_FUNCTION": 1, "RELAY2_PIN": 14,
}
failures = []


def check(cond, what):
    print(("PASS " if cond else "FAIL ") + what, flush=True)
    if not cond:
        failures.append(what)


def dialect(workdir):
    """Python bindings for the Sedna dialect ArduPilot is built with."""
    from pymavlink.generator import mavgen

    class Opts:
        language = "Python3"
        wire_protocol = "2.0"
        validate = False
        output = os.path.join(workdir, "sedna_all.py")
        strict_units = False
        error_limit = 200

    mavgen.mavgen(Opts(), [os.path.join(ROOT, "libraries/GCS_MAVLink/sedna/sedna_all.xml")])
    spec = importlib.util.spec_from_file_location("sedna_all", Opts.output)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class Link:
    def __init__(self, mod):
        self.m = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255, source_component=190)
        self.m.mav = mod.MAVLink(self.m, srcSystem=255, srcComponent=190)
        self.m.mav.robust_parsing = True
        self.status = []   # (time, RELAY_MODE_STATUS)
        self.acks = []
        self.lock = threading.Lock()
        self._stop = False
        threading.Thread(target=self._rx, daemon=True).start()

    def _rx(self):
        last_hb = 0
        while not self._stop:
            if time.time() - last_hb > 1:
                self.m.mav.heartbeat_send(6, 8, 0, 0, 0)
                last_hb = time.time()
            msg = self.m.recv_match(blocking=True, timeout=0.2)
            if msg is None:
                continue
            with self.lock:
                if msg.get_type() == "RELAY_MODE_STATUS":
                    self.status.append((time.time(), msg))
                elif msg.get_type() == "COMMAND_ACK":
                    self.acks.append(msg)

    def relay(self, instance, setting, p3=0, p4=0):
        n = len(self.acks)
        self.m.mav.command_long_send(SYSID, 1, mavutil.mavlink.MAV_CMD_DO_SET_RELAY, 0, instance, setting, p3, p4, 0, 0, 0)
        end = time.time() + 5
        while time.time() < end:
            with self.lock:
                for a in self.acks[n:]:
                    if a.command == mavutil.mavlink.MAV_CMD_DO_SET_RELAY:
                        return a.result
            time.sleep(0.05)
        return None

    def latest(self):
        with self.lock:
            return self.status[-1][1] if self.status else None


def wait_for(fn, timeout, step=0.1):
    end = time.time() + timeout
    while time.time() < end:
        v = fn()
        if v:
            return v
        time.sleep(step)
    return None


def main():
    workdir = tempfile.mkdtemp(prefix="relay-duty-")
    mod = dialect(workdir)
    defaults = os.path.join(workdir, "defaults.parm")
    with open(defaults, "w") as f:
        for k, v in PARAMS.items():
            f.write("%s %s\n" % (k, v))
    sitl = subprocess.Popen(
        [BINARY, "--model", "rover", "--wipe",
         "--defaults", os.path.join(ROOT, "Tools/autotest/default_params/rover.parm") + "," + defaults],
        cwd=workdir, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    link = None
    try:
        time.sleep(2)
        link = Link(mod)
        st = wait_for(link.latest, 20)
        check(bool(st), "RELAY_MODE_STATUS received")
        check(st is not None and st.present & 0b11 == 0b11 and st.duty == 0, "relays 1 and 2 present, none duty cycling")
        n = len(link.status)
        time.sleep(11)
        gaps = [b[0] - a[0] for a, b in zip(link.status[n:], link.status[n + 1:])]
        check(bool(gaps) and max(gaps) <= 5.6, "status at least every 5 s (max gap %.1fs)" % (max(gaps) if gaps else -1))

        # ---- validation ----
        check(link.relay(0, 2, 0.5, 5) == mavutil.mavlink.MAV_RESULT_DENIED, "on time under 1 s refused")
        check(link.relay(0, 2, 3, 0) == mavutil.mavlink.MAV_RESULT_DENIED, "off time 0 refused")
        check(link.relay(5, 2, 3, 3) == mavutil.mavlink.MAV_RESULT_DENIED, "unconfigured relay refused")

        # ---- duty cycle 3 s on / 5 s off on relay 1 ----
        t0 = time.time()
        n = len(link.status)
        check(link.relay(0, 2, 3, 5) == mavutil.mavlink.MAV_RESULT_ACCEPTED, "duty cycle 3 s / 5 s accepted")
        st = wait_for(lambda: [m for _, m in link.status[n:] if m.duty & 1], 2)
        check(bool(st) and time.time() - t0 < 1.0, "status sent at once on the change")
        st = link.latest()
        check(st.duty_on_s[0] == 3 and st.duty_off_s[0] == 5 and st.on & 1, "status: duty 3/5, on phase first")
        # sample the output for two full periods
        samples = []
        end = time.time() + 16
        while time.time() < end:
            m = link.latest()
            samples.append((time.time() - t0, bool(m.on & 1), m.duty_remaining_s[0]))
            time.sleep(0.1)
        edges = [(t, v) for (t, v, _), (_, pv, _) in zip(samples[1:], samples) if v != pv]
        print("   edges:", [(round(t, 1), v) for t, v in edges])
        offs = [t for t, v in edges if not v]
        ons = [t for t, v in edges if v]
        check(len(offs) >= 2 and abs(offs[0] - 3) < 0.8 and abs(offs[1] - 11) < 0.8, "turns off at 3 s and 11 s")
        check(len(ons) >= 1 and abs(ons[0] - 8) < 0.8, "turns on again at 8 s")
        check(all(1 <= r <= 5 for _, _, r in samples), "remaining seconds within the phase")

        # ---- relay 2 independently ----
        check(link.relay(1, 2, 2, 2) == mavutil.mavlink.MAV_RESULT_ACCEPTED, "relay 2 duty 2/2")
        st = wait_for(lambda: (lambda m: m if m.duty & 0b11 == 0b11 else None)(link.latest()), 2)
        check(bool(st) and st.duty_on_s[0] == 3 and st.duty_on_s[1] == 2, "both relays duty cycling with their own times")

        # ---- plain ON overrides the duty cycle ----
        check(link.relay(0, 1) == mavutil.mavlink.MAV_RESULT_ACCEPTED, "relay 1 ON accepted")
        st = wait_for(lambda: (lambda m: m if not m.duty & 1 else None)(link.latest()), 2)
        check(bool(st) and st.on & 1 and st.duty_on_s[0] == 0, "relay 1 no longer duty cycling, on")
        time.sleep(9)
        st = link.latest()
        check(st.on & 1 and not st.duty & 1, "relay 1 stays on after the override (9 s, > a period)")
        check(st.duty & 2, "relay 2 still duty cycling")

        # ---- OFF overrides too, toggle-style setting 3 still works ----
        check(link.relay(1, 0) == mavutil.mavlink.MAV_RESULT_ACCEPTED, "relay 2 OFF accepted")
        time.sleep(5)
        st = link.latest()
        check(not st.duty & 2 and not st.on & 2, "relay 2 off and not duty cycling")
        check(link.relay(1, 3) == mavutil.mavlink.MAV_RESULT_ACCEPTED, "setting 3 still toggles")
        st = wait_for(lambda: (lambda m: m if m.on & 2 else None)(link.latest()), 2)
        check(bool(st), "relay 2 toggled on")

        print("\n%d failure(s)" % len(failures))
        for f in failures:
            print("  - " + f)
        return 1 if failures else 0
    finally:
        if link is not None:
            link._stop = True
        sitl.terminate()
        try:
            sitl.wait(10)
        except subprocess.TimeoutExpired:
            sitl.kill()
        shutil.rmtree(workdir, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
