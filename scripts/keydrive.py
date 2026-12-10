"""Autonomous run with keyboard override, in a terminal (works over SSH, no display needed).

python3 scripts/keydrive.py                  # manual only until you pick a target
python3 scripts/keydrive.py --target cube    # starts searching for the cube straight away
python3 scripts/keydrive.py --camera 0       # USB camera 0 instead of the Pi CSI camera

  arrows    drive by hand: overrides the autonomy while held; it takes over again HOLD_S after you let go
  1 2 3     go find and pick: ball, cube, cylinder
  space     stop: autonomy off, tracks stopped (arrows still work)
  r         release: open the claw and drop what it holds
  + -       manual speed up / down
  q         quit (Ctrl-C also works)

A terminal sends no key-release events, only the key's auto-repeat, so a held arrow counts as held until
HOLD_S after its last repeat. That's also how long the car coasts on after you let go.
"""
import argparse, os, select, sys, termios, time, tty

import arm, drive, main, vision
from robot import Brain, OBJECTS

HOLD_S = 0.6  # > the terminal's auto-repeat delay (~0.5 s), or a held key stutters
ARROWS = {b"\x1b[A": (1, 1), b"\x1b[B": (-1, -1), b"\x1b[D": (-1, 1), b"\x1b[C": (1, -1)}  # up, down, left, right


def keys(fd):
    """Every key pressed since the last call, as byte strings (arrows come as 3-byte escape sequences)."""
    data = b""
    while select.select([fd], [], [], 0)[0]:
        chunk = os.read(fd, 64)
        if not chunk:
            break
        data += chunk
    out = []
    while data:
        n = 3 if data[:2] == b"\x1b[" else 1
        out.append(data[:n]); data = data[n:]
    return out


def status(mode, brain, speed):
    target = f" {brain.target}" if brain.target else ""
    sys.stdout.write(f"\r{mode:<6} {brain.state}{target}  manual speed {speed:.0%}   \x1b[K")
    sys.stdout.flush()


def run():
    ap = argparse.ArgumentParser()
    ap.add_argument("--target", choices=OBJECTS, help="start searching for this object right away")
    ap.add_argument("--camera", default="csi", help="csi (Pi camera, default) or a USB camera index")
    ap.add_argument("--model", help="trained YOLO weights; without it, detect by shape on a plain floor")
    a = ap.parse_args()

    tracks = drive.Tracks(drive.GPIO or drive.FakeGPIO())
    claw = arm.Arm()
    claw.park()  # default pose: arm low and forward, claw closed
    cam, det = vision.open_camera(a.camera), vision.make_detector(a.model)
    if not cam.isOpened():
        print("no camera: autonomy can only search blindly; drive with the arrows")
    elif not det.shapes():
        print("camera not calibrated (python3 scripts/vision.py calibrate ...): the car will only search, never find")
    print(__doc__.split("\n\n")[2])

    brain, speed, last_arrow, arrow = Brain(), 0.6, 0.0, (0, 0)
    if a.target:
        brain.hear("robot"); brain.hear(a.target)

    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    tty.setcbreak(fd)  # keys arrive one at a time, unechoed; output still prints normally
    try:
        while True:
            t0 = time.monotonic()
            for k in keys(fd):
                if k in ARROWS:
                    arrow, last_arrow = ARROWS[k], t0
                elif k == b"q":
                    return
                elif k == b" ":
                    brain, last_arrow = Brain(), 0.0
                elif k in (b"1", b"2", b"3"):
                    brain = Brain(); brain.hear("robot"); brain.hear(OBJECTS[int(k) - 1])
                elif k == b"r":
                    claw.release()
                elif k in (b"+", b"="):
                    speed = min(1.0, speed + 0.1)
                elif k == b"-":
                    speed = max(0.2, speed - 0.1)

            ok, frame = cam.read() if cam.isOpened() else (False, None)
            hit = det.find(frame, brain.target) if ok and brain.target else None
            auto = brain.step(main.to_chassis(*hit[:2]) if hit else None)  # the brain keeps seeing while you drive

            if t0 - last_arrow < HOLD_S:
                mode = "MANUAL"
                tracks.set(arrow[0] * speed, arrow[1] * speed)
            else:
                mode = "AUTO" if brain.target else "IDLE"
                tracks.set(*auto)
            if brain.state == "DONE":
                tracks.stop()
                print(f"\npicking {brain.target} at {brain.dist * 100:.1f} cm")
                claw.pick(brain.target)  # ~6 s; holds the object afterwards ('r' drops it)
                brain = Brain()
            status(mode, brain, speed)
            time.sleep(max(0.0, 1 / main.HZ - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        tracks.estop()
        tracks.close()
        cam.release()
        print()


if __name__ == "__main__":
    run()
