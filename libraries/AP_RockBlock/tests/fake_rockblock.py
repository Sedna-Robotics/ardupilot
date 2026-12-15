#!/usr/bin/env python3
"""
Simulated RockBLOCK 9603 (Iridium SBD AT command set) for SITL testing.

Listens on a TCP port; start SITL with --serialN=tcpclient:127.0.0.1:<port>
and SERIALn_PROTOCOL=52. Implements the subset of the 9603 command set
AP_RockBlock uses, with the modem's real reply formats (echo until ATE0,
READY / status digit / OK for SBDWB, length-prefixed binary SBDRB reply,
+SBDIX six-field reply) and a simulated gateway with an MT queue.

Fault injection: next SBDIX MO status, slow sessions, corrupted SBDRB
checksum, modem reset (echo back on, buffers cleared), garbage bytes,
silence (modem stops answering).
"""

import socket
import threading
import time


class FakeRockBlock:
    IMEI = b"300434063000001"

    def __init__(self, port, baud=19200):
        self.port = port
        self.baud = baud              # replies are paced at this rate, like the real UART
        self.lock = threading.Lock()
        self.send_lock = threading.Lock()
        self.echo = True
        self.flow_control = True      # power-on default (&K3): SBD writes stall until AT&K0
        self.ring_alerts = False      # AT+SBDMTA
        self.areg = 0                 # AT+SBDAREG
        self.registered = False       # any successful SBDIX registers the modem
        self.ring_enabled_network = True   # set False to simulate a missed ring
        self.rings_sent = 0
        self.credits = 0              # Rock7 billing: 1 per 50 bytes each way, 1 per empty mailbox check
        self.sbdixa_count = 0
        self.mo_buffer = b""
        self.mt_buffer = b""
        self.momsn = 0
        self.mtmsn = 0
        self.gateway_mt = []          # queued MT payloads (bytes)
        self.sent_mo = []             # (time, payload) delivered to the gateway
        self.sessions = 0
        self.signal = 4               # live signal (AT+CSQ)
        self.cached_signal = 5        # stale value returned by AT+CSQF
        self.csq_delay = 1.0          # AT+CSQ measures before answering
        self.sbdix_status = []        # MO statuses for upcoming sessions (default 0)
        self.sbdix_delay = 1.0
        self.corrupt_next_sbdrb = 0
        self.silent = False
        self.commands = []            # every AT command seen
        self.conn = None
        self._rx = b""
        self._stop = False
        self._srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._srv.bind(("127.0.0.1", port))
        self._srv.listen(1)
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    # ---- test controls ----
    def queue_mt(self, payload, ring=True):
        assert len(payload) <= 270
        with self.lock:
            self.gateway_mt.append(bytes(payload))
        if ring:
            threading.Thread(target=self._ring, daemon=True).start()

    def _ring(self):
        # the gateway rings a registered modem, and once more 20 s later
        # if the message has not been collected
        for attempt in range(2):
            if attempt:
                time.sleep(20)
            with self.lock:
                waiting = bool(self.gateway_mt)
                ok = self.ring_alerts and self.registered and self.ring_enabled_network and not self.silent
            if not waiting:
                return
            if ok:
                self.rings_sent += 1
                self._send(b"\r\nSBDRING\r\n")

    def reset_modem(self):
        """power-cycle: echo on, buffers cleared"""
        with self.lock:
            self.echo = True
            self.flow_control = True
            self.ring_alerts = False
            self.areg = 0
            self.mo_buffer = b""
            self.mt_buffer = b""

    def inject_garbage(self, data):
        self._send(data)

    def stop(self):
        self._stop = True
        try:
            self._srv.close()
        except OSError:
            pass
        if self.conn:
            self.conn.close()

    # ---- implementation ----
    def _send(self, data):
        if self.conn is None:
            return
        with self.send_lock:
            for i in range(0, len(data), 16):
                chunk = data[i:i + 16]
                try:
                    self.conn.sendall(chunk)
                except OSError:
                    return
                if self.baud:
                    time.sleep(len(chunk) * 10.0 / self.baud)

    def _reply(self, *lines):
        out = b""
        for line in lines:
            out += b"\r\n" + line + b"\r\n"
        self._send(out)

    def _run(self):
        while not self._stop:
            try:
                self.conn, _ = self._srv.accept()
            except OSError:
                return
            self.conn.settimeout(0.1)
            self._rx = b""
            while not self._stop:
                try:
                    data = self.conn.recv(1024)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if not data:
                    break
                self._rx += data
                self._process()

    def _process(self):
        while True:
            if getattr(self, "_wb_expect", None) is not None:
                n = self._wb_expect
                if len(self._rx) < n + 2:
                    return
                payload, csum, self._rx = self._rx[:n], self._rx[n:n + 2], self._rx[n + 2:]
                self._wb_expect = None
                if (sum(payload) & 0xFFFF) != int.from_bytes(csum, "big"):
                    self._reply(b"2", b"OK")
                else:
                    with self.lock:
                        self.mo_buffer = payload
                    self._reply(b"0", b"OK")
                continue
            idx = self._rx.find(b"\r")
            if idx < 0:
                return
            line, self._rx = self._rx[:idx], self._rx[idx + 1:]
            line = line.strip(b"\n")
            if not line:
                continue
            self._command(line)

    def _command(self, line):
        self.commands.append(line.decode(errors="replace"))
        if self.silent:
            return
        if self.echo:
            self._send(line + b"\r")
        cmd = line.upper()
        if cmd == b"AT":
            self._reply(b"OK")
        elif cmd in (b"AT+SBDMTA=0", b"AT+SBDMTA=1"):
            self.ring_alerts = cmd.endswith(b"1")
            self._reply(b"OK")
        elif cmd.startswith(b"AT+SBDAREG="):
            self.areg = int(cmd[11:] or b"0")
            self._reply(b"OK")
        elif cmd == b"AT&K0":
            self.flow_control = False
            self._reply(b"OK")
        elif cmd == b"ATE0":
            self.echo = False
            self._reply(b"OK")
        elif cmd == b"ATE1":
            self.echo = True
            self._reply(b"OK")
        elif cmd.startswith(b"AT+SBDD"):
            which = cmd[7:8]
            with self.lock:
                if which in (b"0", b"2"):
                    self.mo_buffer = b""
                if which in (b"1", b"2"):
                    self.mt_buffer = b""
            self._reply(b"0", b"OK")
        elif cmd == b"AT+CGSN":
            self._reply(self.IMEI, b"OK")
        elif cmd == b"AT+CSQF":
            self._reply(b"+CSQF:%d" % self.cached_signal, b"OK")
        elif cmd == b"AT+CSQ":
            time.sleep(self.csq_delay)
            self._reply(b"+CSQ:%d" % self.signal, b"OK")
        elif cmd.startswith(b"AT+SBDWB="):
            n = int(cmd[9:])
            if n < 1 or n > 340:
                self._reply(b"3", b"OK")
                return
            if self.flow_control:
                # waits for RTS, which the RockBLOCK does not wire: no reply
                return
            self._wb_expect = n
            self._reply(b"READY")
        elif cmd in (b"AT+SBDIX", b"AT+SBDIXA"):
            if cmd == b"AT+SBDIXA":
                self.sbdixa_count += 1
            threading.Thread(target=self._sbdix, daemon=True).start()
        elif cmd == b"AT+SBDRB":
            with self.lock:
                payload = self.mt_buffer
                corrupt = self.corrupt_next_sbdrb > 0
                if corrupt:
                    self.corrupt_next_sbdrb -= 1
            csum = sum(payload) & 0xFFFF
            if corrupt:
                csum ^= 0x5A5A
            self._send(len(payload).to_bytes(2, "big") + payload + csum.to_bytes(2, "big") + b"\r\nOK\r\n")
        else:
            self._reply(b"ERROR")

    def _sbdix(self):
        time.sleep(self.sbdix_delay)
        with self.lock:
            self.sessions += 1
            mo_status = self.sbdix_status.pop(0) if self.sbdix_status else 0
            ok = mo_status <= 4
            mt_status, mt_len = 0, 0
            if ok:
                self.registered = True
                if self.mo_buffer:
                    self.momsn += 1
                    self.sent_mo.append((time.time(), self.mo_buffer))
                if self.gateway_mt:
                    self.mt_buffer = self.gateway_mt.pop(0)
                    self.mtmsn += 1
                    mt_status, mt_len = 1, len(self.mt_buffer)
            if ok:
                mo_len = len(self.mo_buffer)
                self.credits += -(-mo_len // 50) + -(-mt_len // 50)
                if mo_len == 0 and mt_len == 0:
                    self.credits += 1
            queued = len(self.gateway_mt)
            reply = b"+SBDIX: %d, %d, %d, %d, %d, %d" % (mo_status, self.momsn, mt_status, self.mtmsn, mt_len, queued)
        self._reply(reply, b"OK")
