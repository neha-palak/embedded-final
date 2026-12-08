"""Arm test from the keyboard, like arrows.py for the tracks. Works over SSH, no display needed.

python3 scripts/armkeys.py

  up / down     shoulder up / down          left / right   wrist roll
  o / c         claw open / close           + -            step size (1, 2, 5, 10, 20 deg)
  s             stow (arm up, claw open, roll at ROLL_HOLD)
  1-6           run the full pick for ball, cube, cylinder, servo, motor, sensor (6 s)
  x             all servos limp (no pulse)  q              quit (servos keep their last position)

A joint gets no pulse until you first move it, so nothing moves on start. Its first move jumps it from wherever
it is to its start value (shoulder at stow, roll at ROLL_HOLD, claw open) at full speed: keep hands clear.
The line shows each joint's angle and the pulse sent: use it to set CAL in arm.py (command 0, adjust the offset
until the shoulder is level / the claw open / the fingers as in the sim).
Wrist roll starts at 1500 us, which is also "stop" for a continuous-rotation servo: if one small roll step makes
it keep turning, it's that kind (press x).
"""
import math, os, select, sys, termios, tty

import arm

STEPS = (1, 2, 5, 10, 20)
KEYS = {b"\x1b[A": ("shoulder", -1), b"\x1b[B": ("shoulder", 1),    # +ve shoulder = down
        b"\x1b[D": ("wrist_roll", -1), b"\x1b[C": ("wrist_roll", 1),
        b"o": ("claw", -1), b"c": ("claw", 1)}                       # claw angle = closure
START = {"shoulder": math.degrees(arm.REST), "wrist_roll": math.degrees(arm.ROLL_HOLD), "claw": 0.0}

a = arm.Arm()
print(arm.BACKEND_MSG[type(a.pwm).__name__])
deg, live, step = dict(START), set(), 5


def send(joint):
    lo, hi = arm.DOF[joint][2]
    deg[joint] = max(lo, min(hi, deg[joint]))
    a.pwm.set_us(arm.CHANNEL[joint], arm.pulse_us(joint, deg[joint]))
    live.add(joint)


def show(note=""):
    parts = [f"{j} {deg[j]:+.0f}° ({arm.pulse_us(j, deg[j]):.0f} us)" if j in live else f"{j} off"
             for j in ("shoulder", "wrist_roll", "claw")]
    sys.stdout.write("\r" + " | ".join(parts) + f" | step {step}° {note}\x1b[K"); sys.stdout.flush()


fd = sys.stdin.fileno()
saved = termios.tcgetattr(fd)
print(__doc__.strip().split("\n\n")[1])
tty.setcbreak(fd)
try:
    show()
    while True:
        if not select.select([fd], [], [], 0.2)[0]:
            continue
        data = os.read(fd, 64)
        while data:
            n = 3 if data[:2] == b"\x1b[" else 1
            k, data = data[:n], data[n:]
            note = ""
            if k in KEYS:
                joint, sign = KEYS[k]
                if joint in live:
                    deg[joint] += sign * step
                send(joint)  # first press only switches the joint on at its start value
            elif k in (b"+", b"="):
                step = STEPS[min(len(STEPS) - 1, STEPS.index(step) + 1)]
            elif k == b"-":
                step = STEPS[max(0, STEPS.index(step) - 1)]
            elif k == b"s":
                deg.update(START)
                for j in START:
                    send(j)
            elif k in b"123456" and len(k) == 1:
                shape = list(arm.GRIPS)[int(k) - 1]
                show(f"picking {shape}...")
                for j in START:
                    live.add(j)
                a.pick(shape)
                _, s, c = arm.plan(shape)[-1]
                deg.update(shoulder=math.degrees(s), wrist_roll=math.degrees(arm.ROLL_HOLD), claw=math.degrees(c))
                note = f"(holding {shape}; o opens)"
            elif k == b"x":
                for j in START:
                    a.pwm.off(arm.CHANNEL[j])
                live.clear()
                note = "(limp)"
            elif k == b"q":
                raise KeyboardInterrupt
            show(note)
except KeyboardInterrupt:
    pass
finally:
    termios.tcsetattr(fd, termios.TCSADRAIN, saved)
    print()
