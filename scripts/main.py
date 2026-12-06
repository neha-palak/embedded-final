"""The robot: words (voice or keyboard) -> camera -> robot.py -> tracks; when parked, the arm picks.

python3 scripts/main.py                      # type the words (robot, cube, stop, release) instead of speaking
python3 scripts/main.py --voice model.eim    # Edge Impulse keyword model listening on the mic
python3 scripts/main.py --camera csi         # CSI camera instead of USB camera 0
Ctrl-C cuts the tracks (STBY low) and exits.

Calibrate the camera first: python3 scripts/vision.py calibrate floor, then calibrate <object> for each object.
"""
import argparse, math, queue, sys, threading, time

import arm, drive, vision
from robot import Brain

CAM_X = 0.10  # m: camera lens ahead of the chassis centre (on the centreline); measure on the robot
HZ = 20       # control loop rate, same as the sims


def keyboard(words):
    for line in sys.stdin:
        for w in line.lower().split():
            words.put(w)


def voice(words, model, threshold=0.8):
    """Edge Impulse keyword spotting (pip install edge_impulse_linux). Labels must be the words themselves."""
    from edge_impulse_linux.audio import AudioImpulseRunner
    last = {}
    with AudioImpulseRunner(model) as runner:
        runner.init()
        for res, _ in runner.classifier():
            for label, p in res["result"]["classification"].items():
                if p >= threshold and label not in ("noise", "unknown") and time.monotonic() - last.get(label, 0) > 1:
                    last[label] = time.monotonic()  # one word per second at most: no double triggers
                    print(f"heard {label} ({p:.2f})")
                    words.put(label)


def to_chassis(bearing, dist):
    """Camera reading -> bearing and distance from the chassis centre, which robot.py and arm.py use."""
    x, y = dist * math.cos(bearing) + CAM_X, dist * math.sin(bearing)
    return math.atan2(y, x), math.hypot(x, y)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--voice", help="Edge Impulse .eim model file; without it, type the words")
    ap.add_argument("--camera", default="0", help="USB camera index, or csi")
    ap.add_argument("--model", help="trained YOLO weights (training/); without it, detect by shape on a plain floor")
    a = ap.parse_args()

    words = queue.Queue()
    listener = (lambda: voice(words, a.voice)) if a.voice else (lambda: keyboard(words))
    threading.Thread(target=listener, daemon=True).start()

    tracks = drive.Tracks(drive.GPIO or drive.FakeGPIO())  # quiet fake off the Jetson
    claw = arm.Arm()
    claw.stow()
    cam, det = vision.open_camera(a.camera), vision.make_detector(a.model)
    if not det.shapes():
        print("camera not calibrated: run python3 scripts/vision.py calibrate <object> for each (and calibrate floor first without --model)")
    brain, state = Brain(), None
    print("ready: say or type 'robot' then an object")
    try:
        while True:
            t0 = time.monotonic()
            while not words.empty():
                w = words.get()
                if w == "release":
                    claw.stow()  # opens the claw: drops what it holds
                brain.hear(w)
            ok, frame = cam.read()
            hit = det.find(frame, brain.target) if ok and brain.target else None
            tracks.set(*brain.step(to_chassis(*hit[:2]) if hit else None))
            if brain.state != state:
                state = brain.state
                print(state, brain.target or "")
            if state == "DONE":
                tracks.stop()
                print(f"picking {brain.target} at {brain.dist * 100:.1f} cm")
                claw.pick(brain.target)  # ~6 s; holds the object afterwards
                brain, state = Brain(), None
                print("ready for the next command ('release' drops it)")
            time.sleep(max(0.0, 1 / HZ - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        tracks.estop()
        tracks.close()
        cam.release()


if __name__ == "__main__":
    main()
