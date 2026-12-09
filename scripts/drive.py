"""Track motors: TB6612 driver on the Jetson 40-pin header (physical BOARD pin numbers).

The three hardware PWM pins (15, 32, 33) drive the arm servos, so track speed is software PWM on plain GPIO
pins 16 and 18: a background thread switches them at PWM_HZ. DC motors smooth out its timing jitter; servos
couldn't. TB6612: PWMA / PWMB must be tied high, AIN1 / BIN1 carry the speed PWM, AIN2 / BIN2 the direction.

On the Jetson:   python3 drive.py   -> each track fwd/back, speed ramp, STBY kill test.
On a laptop:     same command, runs against FakeGPIO and prints the pin writes.
"""
import threading, time

LEFT_PWM, LEFT_DIR = 16, 29    # wired to AIN2 (software PWM), AIN1: swapped on the driver (Dec 9) to reverse the left track
RIGHT_PWM, RIGHT_DIR = 18, 31  # BIN1 (software PWM), BIN2
STBY = 7
PWM_HZ = 100  # software PWM: one on/off cycle every 10 ms
MAX_DUTY = 70  # TT motors are rated 3-6 V; 70% of a 2S pack (8.4 V) is ~5.9 V

try:
    import Jetson.GPIO as GPIO
except ImportError:
    GPIO = None


class FakeGPIO:
    """Just enough of Jetson.GPIO to run off-robot. Keeps pin state for the sim and the tests."""
    BOARD, OUT, LOW, HIGH = "BOARD", "OUT", 0, 1

    def __init__(self, verbose=False):
        self.level, self.duty, self.verbose = {}, {}, verbose

    def _log(self, *a):
        if self.verbose:
            print("[gpio]", *a)

    def setwarnings(self, _): pass
    def setmode(self, _): pass
    def cleanup(self): self._log("cleanup")

    def setup(self, pin, _mode, initial=0):
        self.level[pin] = initial

    def output(self, pin, value):
        self.level[pin] = value
        self._log(f"pin {pin} = {'HIGH' if value else 'LOW'}")

    def PWM(self, pin, _hz):
        gpio = self

        class _PWM:
            def start(self, d): self.ChangeDutyCycle(d)
            def stop(self): self.ChangeDutyCycle(0)
            def ChangeDutyCycle(self, d):
                gpio.duty[pin] = d
                gpio._log(f"pin {pin} duty {d:.0f}%")
        return _PWM()


class SoftPWM:
    """PWM on plain GPIO pins from one background thread, with Jetson.GPIO's PWM interface per pin."""

    def __init__(self, g, pins, hz):
        self.g, self.period, self.duty = g, 1.0 / hz, {p: 0.0 for p in pins}
        for p in pins:
            g.setup(p, g.OUT, initial=g.LOW)
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        level = {p: None for p in self.duty}
        t0 = time.monotonic()
        while self.running:
            duty = dict(self.duty)
            for p, d in duty.items():  # rising edge for every pin that's on at all
                self._out(level, p, d > 0)
            for p, d in sorted(duty.items(), key=lambda kv: kv[1]):  # falling edges in order of duty
                if 0 < d < 100:
                    time.sleep(max(0.0, t0 + self.period * d / 100 - time.monotonic()))
                    self._out(level, p, False)
            t0 += self.period
            time.sleep(max(0.0, t0 - time.monotonic()))
            if time.monotonic() - t0 > self.period:  # fell behind (busy CPU): restart the cycle clock
                t0 = time.monotonic()
        for p in self.duty:
            self.g.output(p, self.g.LOW)

    def _out(self, level, p, on):
        if level[p] != on:  # only write on a change: a GPIO write costs tens of us
            self.g.output(p, self.g.HIGH if on else self.g.LOW)
            level[p] = on

    def channel(self, pin):
        pwm = self

        class _Pin:
            def start(self, d): self.ChangeDutyCycle(d)
            def stop(self): self.ChangeDutyCycle(0)
            def ChangeDutyCycle(self, d): pwm.duty[pin] = max(0.0, min(100.0, d))
        return _Pin()

    def close(self):
        self.running = False
        self.thread.join(timeout=1)


def to_pins(speed):
    """speed -1..1 -> (dir level, PWM duty %). Reverse is inverted: dir HIGH, duty = 100 - speed."""
    speed = max(-1.0, min(1.0, speed))
    d = abs(speed) * MAX_DUTY
    return (0, d) if speed >= 0 else (1, 100 - d)


class Tracks:
    def __init__(self, gpio=None):
        self.g = g = gpio or GPIO or FakeGPIO(verbose=True)
        g.setwarnings(False)
        g.setmode(g.BOARD)
        for pin in (LEFT_DIR, RIGHT_DIR):
            g.setup(pin, g.OUT, initial=g.LOW)
        g.setup(STBY, g.OUT, initial=g.HIGH)
        # FakeGPIO records duty directly (the sims read it back); real pins get the software PWM thread
        self.soft = None if isinstance(g, FakeGPIO) else SoftPWM(g, (LEFT_PWM, RIGHT_PWM), PWM_HZ)
        self.pwm = {p: g.PWM(p, PWM_HZ) if self.soft is None else self.soft.channel(p) for p in (LEFT_PWM, RIGHT_PWM)}
        for p in self.pwm.values():
            p.start(0)

    def set(self, left, right):
        for pwm, dirpin, speed in ((LEFT_PWM, LEFT_DIR, left), (RIGHT_PWM, RIGHT_DIR, right)):
            level, duty = to_pins(speed)
            self.g.output(dirpin, level)
            self.pwm[pwm].ChangeDutyCycle(duty)

    def stop(self):
        self.set(0, 0)

    def estop(self):
        """Hardware stop: STBY LOW cuts both H-bridges whatever the PWM says."""
        self.g.output(STBY, self.g.LOW)

    def enable(self):
        self.g.output(STBY, self.g.HIGH)

    def close(self):
        self.stop()
        for p in self.pwm.values():
            p.stop()
        if self.soft:
            self.soft.close()
        self.g.cleanup()
        self.pwm.clear()  # drop PWM objects now, not in __del__ at interpreter shutdown


if __name__ == "__main__":
    t = Tracks()
    try:
        for name, l, r in (("left fwd", .5, 0), ("left back", -.5, 0),
                           ("right fwd", 0, .5), ("right back", 0, -.5)):
            print(name); t.set(l, r); time.sleep(1.5); t.stop(); time.sleep(.5)
        print("ramp both 0 -> 100%")
        for i in range(11):
            t.set(i / 10, i / 10); time.sleep(.3)
        print("STBY kill (tracks should stop instantly)")
        t.estop(); time.sleep(1); t.stop(); t.enable()
    finally:
        t.close()
