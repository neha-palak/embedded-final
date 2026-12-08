"""Minimal drive test: arrow keys move the tracks. No camera, no arm, no autonomy.

python3 scripts/arrows.py
  arrows  drive while held (stops ~0.6 s after release)    space  stop    + -  speed    q  quit
"""
import os, select, sys, termios, time, tty

import drive

HOLD_S = 0.6  # a terminal sends no key-release, only auto-repeat: a key counts as held this long after its last repeat
ARROWS = {b"\x1b[A": ("forward", 1, 1), b"\x1b[B": ("back", -1, -1),
          b"\x1b[D": ("left", -1, 1), b"\x1b[C": ("right", 1, -1)}

fd = sys.stdin.fileno()
saved = termios.tcgetattr(fd)
t = drive.Tracks()
speed, cmd, last = 0.6, None, 0.0
print(__doc__.strip().splitlines()[-1].strip())
tty.setcbreak(fd)
try:
    while True:
        now = time.monotonic()
        data = os.read(fd, 64) if select.select([fd], [], [], 0.05)[0] else b""
        while data:
            n = 3 if data[:2] == b"\x1b[" else 1
            k, data = data[:n], data[n:]
            if k in ARROWS:
                cmd, last = ARROWS[k], now
            elif k == b" ":
                cmd = None
            elif k in (b"+", b"="):
                speed = min(1.0, speed + 0.1)
            elif k == b"-":
                speed = max(0.2, speed - 0.1)
            elif k == b"q":
                raise KeyboardInterrupt
        if cmd and now - last < HOLD_S:
            name, l, r = cmd
            t.set(l * speed, r * speed)
        else:
            name, cmd = "stop", None
            t.stop()
        sys.stdout.write(f"\r{name:<8} speed {speed:.0%}  \x1b[K"); sys.stdout.flush()
except KeyboardInterrupt:
    pass
finally:
    termios.tcsetattr(fd, termios.TCSADRAIN, saved)
    t.close()
    print()
