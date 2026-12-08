"""One-servo test on a Jetson PWM pin: 15 by default (the shoulder since Dec 9), or 32 / 33 with --pin.
For the whole arm use `python3 arm.py test`.

python3 scripts/servo15.py claw     # claw (pin 33 unless --pin): open, close slowly to 30 deg, open (angles and CAL from arm.py)
python3 scripts/servo15.py          # unknown servo: centre, small moves either side, centre, then no pulse (limp)
python3 scripts/servo15.py 1700     # hold one pulse width (us) until Ctrl-C, e.g. to find a position
python3 scripts/servo15.py --pin 32 # same tests on pin 32 or 33 (wrist roll / claw)

Wiring: servo signal -> the pin, servo ground -> any Jetson GND (e.g. pin 6) AND the servo supply's ground,
servo red -> its own 5-6 V supply, never a Jetson pin.
Pin 15's PWM controller (3280000.pwm) can't run slower than about 195 Hz, so this sends servo pulses at 200 Hz
instead of the usual 50 Hz. Position depends only on the pulse width; most servos accept it, some analog ones
buzz or warm up (stop if it gets hot).
"""
import sys, time

import Jetson.GPIO as GPIO

import arm

PIN, HZ = 15, 200
for i, a in enumerate(sys.argv):
    if a.startswith("--pin"):  # --pin 33, --pin=33 or --pin33
        rest = a[5:].lstrip("=")
        PIN = int(rest or sys.argv[i + 1])
        del sys.argv[i:i + (1 if rest else 2)]
        break
    assert PIN in (15, 32, 33), "only pins 15, 32 and 33 have hardware PWM"
if sys.argv[1:2] == ["claw"] and not any(a.startswith("--pin") for a in sys.argv):
    PIN = arm.PIN[arm.CHANNEL["claw"]]
print(f"pin {PIN}")
PERIOD_US = 1e6 / HZ

GPIO.setwarnings(False)
GPIO.setmode(GPIO.BOARD)
pwm = GPIO.PWM(PIN, HZ)  # don't GPIO.setup() a PWM pin first (see drive.py)


def pulse(us, note=""):
    print(f"{us:.0f} us  {note}")
    pwm.ChangeDutyCycle(100 * us / PERIOD_US)


def claw_test():
    last = None
    for deg, note in ((0, "open (first pulse: the claw jumps here)"), (30, "closes to 30 deg, slowly"), (0, "opens again")):
        print(f"claw {deg} deg ({arm.pulse_us('claw', deg):.0f} us): {note}")
        for i in range(1, 51) if last is not None else ():  # 1 s ramp after the first position
            pwm.ChangeDutyCycle(100 * arm.pulse_us("claw", last + (deg - last) * i / 50) / PERIOD_US)
            time.sleep(0.02)
        if last is None:
            pwm.ChangeDutyCycle(100 * arm.pulse_us("claw", deg) / PERIOD_US)
        last = deg
        time.sleep(1.5)
    print("done: pulse off, claw limp. Did it open, close partway, open again?")
    print("If 'open' wasn't fully open, or the fingers pressed shut, the claw's zero is off (CAL['claw'] in arm.py):")
    print("find the open position with  python3 scripts/servo15.py <us>  and tell Claude the number.")


def generic_test():
    for us, note in ((1500, "centre (first pulse: the servo jumps here)"), (1300, "about 20 deg one way"),
                     (1500, "centre"), (1700, "about 20 deg the other way"), (1500, "centre")):
        pulse(us, note)
        time.sleep(1.5)
    print(f"done: pulse off, servo limp. If it moved with each line, the servo and pin {PIN} work.")
    print("If it kept turning instead of stopping at each step, it is a continuous-rotation servo.")


try:
    pwm.start(0)
    if sys.argv[1:2] == ["claw"]:
        claw_test()
    elif len(sys.argv) > 1:
        pulse(float(sys.argv[1]), "(holding; Ctrl-C stops)")
        while True:
            time.sleep(1)
    else:
        generic_test()
except KeyboardInterrupt:
    pass
finally:
    pwm.stop()
    GPIO.cleanup()
