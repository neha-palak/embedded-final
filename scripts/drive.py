"""Track motors: DRV8833-style driver on the Jetson 40-pin header (physical BOARD pin numbers).

On the Jetson:   python3 drive.py   -> each track fwd/back, speed ramp, STBY kill test.
On a laptop:     same command, runs against FakeGPIO and prints the pin writes.
"""
import time

LEFT_PWM, LEFT_DIR = 32, 29    # AIN1, AIN2
RIGHT_PWM, RIGHT_DIR = 33, 31  # BIN1, BIN2
STBY = 7
PWM_HZ = 1000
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
        for pin in (LEFT_DIR, RIGHT_DIR, LEFT_PWM, RIGHT_PWM):
            g.setup(pin, g.OUT, initial=g.LOW)
        g.setup(STBY, g.OUT, initial=g.HIGH)
        self.pwm = {p: g.PWM(p, PWM_HZ) for p in (LEFT_PWM, RIGHT_PWM)}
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
        self.g.cleanup()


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
