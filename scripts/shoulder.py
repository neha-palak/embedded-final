"""Interactive shoulder control: type an angle, the arm goes there and holds until the next one.

python3 scripts/shoulder.py

At the prompt:
  -45        arm angle in deg: -90 = straight up, 0 = level, 30 = max down (limits from arm.DOF)
  u1500      raw pulse in us (500..2500), ignores arm.CAL: for finding where level really is
  +  / -     step 5 deg down / up from the current angle (++ / -- for 1 deg)
  off        stop the pulse (servo limp; the arm may drop)
  q          quit (pulse off)

Moves ramp over about 1 s so the servo doesn't jerk the arm or pull a current spike.
Angles go through arm.pulse_us, so they are only right once the horn is seated with the arm level at 1833 us
(or CAL['shoulder'] is fixed). Servo red goes to its own 5-6 V supply, ground shared with the Jetson.
"""
import time

import Jetson.GPIO as GPIO

import arm

PIN = arm.PIN[arm.CHANNEL["shoulder"]]
HZ = arm.SERVO_HZ
PERIOD_US = 1e6 / HZ
LO, HI = arm.DOF["shoulder"][2]


def deg_to_us(deg):
    return arm.pulse_us("shoulder", deg)


def us_to_deg(us):
    """Inverse of arm.pulse_us for the shoulder (unclamped, for display)."""
    off, sign = arm.CAL["shoulder"]
    servo = (us - arm.PULSE_US[0]) * arm.SPAN["shoulder"] / (arm.PULSE_US[1] - arm.PULSE_US[0])
    return (servo - off) / sign


GPIO.setwarnings(False)
GPIO.setmode(GPIO.BOARD)
pwm = GPIO.PWM(PIN, HZ)  # don't GPIO.setup() a PWM pin first (see drive.py)
pwm.start(0)
cur_us = None  # None = no pulse yet / limp


def move(us):
    """Ramp from the current pulse to us (jump if there is none yet), then hold."""
    global cur_us
    us = max(arm.PULSE_US[0], min(arm.PULSE_US[1], us))
    if cur_us is None:
        pwm.ChangeDutyCycle(100 * us / PERIOD_US)
    else:
        for i in range(1, 51):
            pwm.ChangeDutyCycle(100 * (cur_us + (us - cur_us) * i / 50) / PERIOD_US)
            time.sleep(0.02)
    cur_us = us
    print(f"  holding {us:.0f} us = {us_to_deg(us):+.1f} deg (0 level, -90 up)")


print(f"shoulder on pin {PIN}, {HZ} Hz. Range {LO}..{HI} deg. "
      "Type an angle, u<us>, + / - (5 deg), ++ / -- (1 deg), off, q.")
print("First command: the arm jumps there from wherever it is. Keep hands clear.")
try:
    while True:
        cmd = input("shoulder> ").strip().lower()
        if not cmd:
            continue
        if cmd in ("q", "quit", "exit"):
            break
        if cmd == "off":
            pwm.ChangeDutyCycle(0)
            cur_us = None
            print("  pulse off, servo limp")
            continue
        try:
            if cmd.startswith("u"):
                move(float(cmd[1:]))
            elif cmd in ("+", "-", "++", "--"):
                if cur_us is None:
                    print("  give an angle first")
                    continue
                step = (5 if len(cmd) == 1 else 1) * (1 if cmd[0] == "+" else -1)
                move(deg_to_us(max(LO, min(HI, us_to_deg(cur_us) + step))))
            else:
                deg = float(cmd)
                if not LO <= deg <= HI:
                    print(f"  {deg} is outside {LO}..{HI}; clamped")
                move(deg_to_us(deg))
        except ValueError:
            print("  ? type e.g. -45, u1500, +, -, off or q")
except (KeyboardInterrupt, EOFError):
    print()
finally:
    pwm.stop()
    GPIO.cleanup()
    print("pulse off, done")
