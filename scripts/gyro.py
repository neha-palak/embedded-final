"""Heading from the MPU-6050's z gyro (bus 7, 0x68), integrated in a background thread.

Used to keep the blind creep straight (console.py / main.py): the tracks aren't matched, so an open-loop creep curves.
python3 scripts/gyro.py     # prints the heading live; turn the robot by hand to check the sign (left = +)
"""
import collections, threading, time

BUS, ADDR = 7, 0x68
SIGN = 1.0      # +1 if the chip's z axis points up (left turn = +); flip if a left turn by hand reads -
HOLD_FF = 0.12  # fixed creep trim (= robot.BLIND_TRIM, the console's slider) (left x(1-t), right x(1+t)): open loop at 0.5/0.5 turned 13.4 deg right in 1.8 s (Dec 11)
HOLD_KI = 0.2   # + this much per degree-second of error (P alone sat 1.5 deg short of a 1.8 deg aim)
HOLD_K = 0.05   # + this much trim per degree off the target heading; t capped at HOLD_MAX. With HOLD_KI 0.2 and
#                 BLIND_TRIM 0.12 this picked the duck 3 times running (Dec 11): leave it unless a log shows a miss
HOLD_MAX = 0.4
STILL_SPREAD = 3.0  # deg/s: raw rate may wander this little over 0.5 s to count as standing still


class Gyro:
    def __init__(self):
        from smbus2 import SMBus
        self.bus = SMBus(BUS)
        for reg, val in ((0x6B, 0), (0x1B, 0), (0x1A, 3)):  # wake up; +-250 deg/s = 131 LSB per deg/s; 44 Hz low-pass
            for attempt in range(5):  # the bus sometimes NAKs once (Errno 121, Dec 11)
                try:
                    self.bus.write_byte_data(ADDR, reg, val)
                    break
                except OSError:
                    if attempt == 4:
                        raise
                    time.sleep(0.05)
        self.heading, self.bias, self.target, self.lock = 0.0, 0.0, 0.0, threading.Lock()
        self.sum, self.last_trim = 0.0, None  # integral of the creep's heading error
        self.raw = collections.deque(maxlen=100)   # last ~0.5 s of raw rates, for re-zeroing while parked
        self.parked, self.parked_since = False, 0.0  # set by the caller: tracks commanded to stand still
        self.past = collections.deque(maxlen=400)  # (time, heading), ~2 s: a camera frame is older than 'now'
        self.bias = sum(self._rate_raw() for _ in self._ticks(200, 0.005)) / 200  # robot still: ~1 s
        self.alive = True
        threading.Thread(target=self._loop, daemon=True).start()

    @staticmethod
    def _ticks(n, dt):
        for i in range(n):
            time.sleep(dt)
            yield i

    def _rate_raw(self):
        hi, lo = self.bus.read_i2c_block_data(ADDR, 0x47, 2)
        v = (hi << 8) | lo
        return (v - 65536 if v > 32767 else v) / 131.0

    def _loop(self):
        t = time.monotonic()
        while self.alive:
            time.sleep(0.005)
            try:
                raw = self._rate_raw()
            except OSError:
                continue
            now = time.monotonic()
            self.raw.append(raw)
            # Re-zero whenever the robot has stood still for a moment. The zero taken at start-up can't be trusted:
            # on Dec 11 the console was started while the robot was being put down, the heading then ran away at
            # 10 deg/s, and the creep steered hard left against a turn that wasn't happening.
            if (self.parked and now - self.parked_since > 0.6 and len(self.raw) == self.raw.maxlen
                    and max(self.raw) - min(self.raw) < STILL_SPREAD):
                self.bias = sum(self.raw) / len(self.raw)
            r = SIGN * (raw - self.bias)
            with self.lock:
                self.heading += r * (now - t)
                self.past.append((now, self.heading))
            t = now

    def park(self, still):
        """Tell the gyro whether the tracks are commanded to stand still (it re-zeroes its drift then)."""
        if still and not self.parked:
            self.parked_since = time.monotonic()
        self.parked = still

    def reset(self, target=0.0):
        """Zero the heading here; the creep then steers to `target` deg from it (+ = left): the aim error left at SETTLE."""
        with self.lock:
            self.heading, self.target = 0.0, target
            self.past.clear()
        self.sum, self.last_trim = 0.0, None

    def ago(self, secs):
        """Heading `secs` ago (where the robot pointed when a camera frame was taken)."""
        when = time.monotonic() - secs
        with self.lock:
            for t, h in reversed(self.past):
                if t <= when:
                    return h
            return self.past[0][1] if self.past else self.heading

    def trim(self, ff=HOLD_FF):
        """Creep trim that steers back to the heading at the last reset (+ = turn left); ff = fixed part."""
        err, now = self.target - self.heading, time.monotonic()
        if self.last_trim is not None and now - self.last_trim < 0.3:  # called every drive tick while creeping
            self.sum = max(-1.0, min(1.0, self.sum + err * (now - self.last_trim)))
        self.last_trim = now
        return max(-HOLD_MAX, min(HOLD_MAX, ff + HOLD_K * err + HOLD_KI * self.sum))

    def close(self):
        self.alive = False


if __name__ == "__main__":
    g = Gyro()
    print(f"bias {g.bias:+.2f} deg/s; turn the robot left by hand: the heading should go +")
    while True:
        print(f"\rheading {g.heading:+7.1f} deg", end="", flush=True)
        time.sleep(0.1)
