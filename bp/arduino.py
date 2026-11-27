"""Serial link to the BallPlateBalance firmware (BP05 protocol + ARM DIRECT)."""
from __future__ import annotations

import threading
import time

import serial


class Arduino:
    def __init__(self, port, baud=115200):
        self.port = port
        self.baud = baud
        self.ser = None
        self.applied = None            # (us0, us1) last pulse widths applied, as reported by the firmware
        self.t_applied = None
        self.center = None             # EEPROM centre (us0, us1)
        self.armed = False
        self.direct = False
        self.lines = []                # log of the received lines (t, text)
        self._stop = threading.Event()
        self._cond = threading.Condition()
        self._thread = None

    def open(self, wait_s=4.0):
        self.ser = serial.Serial(self.port, self.baud, timeout=0.05, write_timeout=0.2)
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()
        # Opening the port resets the UNO: wait for READY, otherwise ask HELLO.
        if not self.wait_for(lambda: self.center is not None, wait_s):
            self.send("HELLO")
            if not self.wait_for(lambda: self.center is not None, 2.0):
                raise RuntimeError("Arduino does not answer with BP05 READY / STATE")
        self.send("HELLO")
        if not self.wait_for(lambda: any("BPD1" in r for _, r in self.lines), 1.5):
            raise RuntimeError("The firmware does not support ARM DIRECT: upload BallPlateBalance.ino")
        return self

    def _read_loop(self):
        buf = b""
        while not self._stop.is_set():
            try:
                # read(1) returns at the first byte; then take at once everything that has arrived.
                # (read(256) would wait for 256 bytes or the 50 ms timeout: useless latency)
                buf += self.ser.read(1)
                n = self.ser.in_waiting
                if n:
                    buf += self.ser.read(n)
            except serial.SerialException:
                break
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                self._handle(raw.decode(errors="replace").strip(), time.perf_counter())

    def _handle(self, line, t):
        with self._cond:
            self.lines.append((t, line))
            if len(self.lines) > 5000:
                del self.lines[:1000]
            p = line.split()
            if line.startswith("A ") and len(p) == 3:
                self.applied = (int(p[1]), int(p[2])); self.t_applied = t
            elif line.startswith("STATE ") and len(p) == 6:
                self.armed = p[1] == "1"
                self.applied = (int(p[2]), int(p[3])); self.t_applied = t
                self.center = (int(p[4]), int(p[5]))
            elif line.startswith("MODE DIRECT"):
                self.direct = True
            elif line.startswith("STOPPED") or line.startswith("FAULT"):
                self.armed = False; self.direct = False
            self._cond.notify_all()

    def wait_for(self, cond, timeout):
        with self._cond:
            return self._cond.wait_for(cond, timeout=timeout)

    def send(self, text):
        self.ser.write((text + "\n").encode())

    def arm_direct(self):
        self.send("ARM DIRECT")
        if not self.wait_for(lambda: self.direct and self.armed, 1.0):
            raise RuntimeError("ARM DIRECT not confirmed: " + str(self.lines[-5:]))

    def set(self, us0, us1):
        self.send(f"SET {int(us0)} {int(us1)}")

    def recent_errors(self, after_t):
        with self._cond:
            return [r for t, r in self.lines
                    if t > after_t and (r.startswith("ERR") or r.startswith("FAULT") or "TIMEOUT" in r)]

    def stop(self, center_first=True, destination=None):
        """Move the plate with a gentle ramp to `destination` (default: EEPROM centre), then switch the pulses off."""
        if self.ser is None:
            return
        try:
            if center_first and self.armed and self.center:
                # Gentle ramp (max 4 us every 20 ms = 200 us/s) towards the destination,
                # then half a second still before switching off: no jerk at the end of a run.
                dest = [int(round(d)) for d in (destination or self.center)]
                # safety: destination within +-150 us of the EEPROM centre
                dest = [max(c - 150, min(c + 150, d)) for c, d in zip(self.center, dest)]
                pos = [int(p) for p in (self.applied or self.center)]
                for _ in range(200):          # at most 4 s of ramp
                    if not self.armed or pos == dest:
                        break
                    pos = [p + max(-4, min(4, d - p)) for d, p in zip(dest, pos)]
                    self.set(*pos)
                    time.sleep(0.02)
                t_end = time.perf_counter() + 0.5
                while self.armed and time.perf_counter() < t_end:
                    self.set(*pos)
                    time.sleep(0.1)
            self.send("STOP")
            self.wait_for(lambda: not self.armed, 1.0)
        except serial.SerialException:
            pass

    def close(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1)
        if self.ser:
            self.ser.close()
