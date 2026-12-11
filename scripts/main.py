"""The robot: words (voice or keyboard) -> camera -> robot.py -> tracks; when parked, the arm picks.

python3 scripts/main.py                      # type the words (robot, cube, stop, release) instead of speaking
python3 scripts/main.py --voice model.eim    # Edge Impulse keyword model listening on the mic
python3 scripts/main.py --camera 0           # USB camera 0 instead of the Pi CSI camera
python3 scripts/main.py --no-view            # no camera window (it opens by default when there's a display)
Ctrl-C (or q in the camera window) cuts the tracks (STBY low) and exits.
The camera window shows every detection (green), the target being chased (yellow), the robot's state, and the target's
distance and bearing from the chassis centre. Type the words in the terminal, not the window.

Calibrate the camera first: python3 scripts/vision.py calibrate floor, then calibrate <object> for each object.
"""
import argparse, json, math, os, queue, sys, threading, time

import arm, drive, gyro, robot, vision
from robot import Brain

CAM_X = 0.235  # m: camera lens ahead of the chassis centre, arm parked (Dec 11: USB camera on the claw, measured 23-24 cm)
RELEASE_BACK = 0.15  # m the base backs away after dropping a part, before the claw closes (default pose)
CAM_Y = 0.03   # m: lens left of the claw's centre (measured Dec 11): +ve = the claw lands that much further left.
#              7 cm (Dec 11) aligned the part at the image's right edge, where detections drop out: set to the lens offset
CREEP_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "drive_cal.json")  # written by creep.py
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
    x, y = dist * math.cos(bearing) + CAM_X, dist * math.sin(bearing) + CAM_Y
    return math.atan2(y, x), math.hypot(x, y)


def show(frame, det, blobs, brain, hit):
    """Camera window: detections, the target being chased, state and target distance. True if q was pressed."""
    cv2 = vision.cv2
    vision.draw(frame, det, blobs)
    line = f"{brain.state} {brain.target or ''}"
    if hit:
        x, y, w, h = hit[2]
        cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 255), 3)
        bearing, dist = to_chassis(*hit[:2])
        line += f"  {dist * 100:.0f} cm, {math.degrees(bearing):+.0f} deg"
    elif brain.target and not det.ready(brain.target):
        line += "  (not calibrated: can't be found)"
    cv2.putText(frame, line, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
    cv2.putText(frame, line, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    cv2.imshow("robot camera", frame)
    return cv2.waitKey(1) & 0xFF == ord("q")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--voice", help="Edge Impulse .eim model file; without it, type the words")
    ap.add_argument("--camera", default="csi", help="csi (Pi camera, default) or a USB camera index")
    ap.add_argument("--cam-x", type=float, help="cm from the chassis centre forward to the lens (default 23.5)")
    ap.add_argument("--no-search", action="store_true", help="stand still until the part is seen, instead of spinning to look for it")
    ap.add_argument("--here", action="store_true", help="part already placed under the claw: pick it without driving")
    ap.add_argument("--no-view", action="store_true", help="no camera window")
    ap.add_argument("--model", help="trained YOLO weights (training/); without it, detect by shape on a plain floor")
    a = ap.parse_args()
    if a.cam_x is not None:
        globals()["CAM_X"] = a.cam_x / 100

    words = queue.Queue()
    listener = (lambda: voice(words, a.voice)) if a.voice else (lambda: keyboard(words))
    threading.Thread(target=listener, daemon=True).start()

    tracks = drive.Tracks(drive.GPIO or drive.FakeGPIO())  # quiet fake off the Jetson
    if a.here:
        tracks.estop()  # STBY low: the base can't move in this mode
    claw = arm.Arm()
    claw.park()  # default pose: arm low and forward, claw closed (a pick opens it first)
    cam, det = vision.open_camera(a.camera), vision.make_detector(a.model)
    if not a.here and not det.shapes() and not any(map(det.ready, arm.GRIPS)):
        print("camera not calibrated: run python3 scripts/vision.py calibrate <object> for each (and calibrate floor first without --model)")
    blind = json.load(open(CREEP_FILE))["speed"] if os.path.exists(CREEP_FILE) else None
    if not blind and not a.here:
        print("no blind finish: run python3 scripts/creep.py once, or the claw will hide the part before it parks")
    brain, state = Brain(blind), None
    try:
        gy = gyro.Gyro()  # keeps the blind creep straight
    except Exception as e:
        gy = None
        print("no gyro, blind creep uses the fixed balance only:", e)
    view = not a.no_view and bool(os.environ.get("DISPLAY"))
    print("ready: say or type 'robot' then an object" + ("  (camera window open; type in this terminal)" if view else ""))
    try:
        while True:
            t0 = time.monotonic()
            while not words.empty():
                w = words.get()
                if w == "release":
                    def back():  # 5 cm back at the creep speed before the claw closes again
                        tracks.set(-robot.BLIND_CMD, -robot.BLIND_CMD)
                        time.sleep(RELEASE_BACK / (blind or 0.19))
                        tracks.stop()
                    claw.release(back)  # opens the claw (drops what it holds), backs off, default pose
                if w == "stop" and brain.state == "BLIND":
                    tracks.stop(); claw.park()
                brain.hear(w)
            ok, frame = cam.read()
            blobs = det.blobs(frame) if ok and (view or brain.target) else []  # one detector run per frame
            if a.here and brain.target:
                seen = any(b[1] == brain.target for b in blobs)
                print(f"camera {'sees' if seen else 'does not see'} {brain.target}; picking in place")
                claw.clear()
                claw.pick(brain.target, arm.CLEAR)  # ~8 s; holds the object afterwards
                brain = Brain(blind)
                print("ready for the next command ('release' drops it)")
                continue
            hit = det.find(frame, brain.target, blobs) if ok and brain.target else None
            move = brain.step(to_chassis(*hit[:2]) if hit else None)
            if brain.state == "BLIND" and any(move):  # creep balance + gyro heading hold (tracks aren't matched)
                t = gy.trim(robot.BLIND_TRIM) if gy else robot.BLIND_TRIM
                move = (move[0] * (1 - t), move[1] * (1 + t))
            move = (0, 0) if a.no_search and brain.state == "SEARCH" else move
            tracks.set(*move)
            if gy:
                gy.park(not any(move))
            if view and ok and show(frame, det, blobs, brain, hit):
                break
            if brain.state != state:
                state = brain.state
                print(state, brain.target or "")
            if state == "BLIND" and brain.until is None:
                tracks.stop()
                claw.clear()  # 0.8 s; the blind clock starts on the next step
                if gy:
                    gy.reset(math.degrees(brain.aim))
            if state == "DONE":
                tracks.stop()
                print(f"picking {brain.target} at {brain.dist * 100:.1f} cm")
                claw.pick(brain.target, arm.CLEAR if blind else arm.REST)  # ~6 s; holds the object afterwards
                brain, state = Brain(blind), None
                print("ready for the next command ('release' drops it)")
            time.sleep(max(0.0, 1 / HZ - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        tracks.estop()
        tracks.close()
        cam.release()
        if view:
            vision.cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
