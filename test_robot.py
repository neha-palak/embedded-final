"""python3 test_robot.py -- fails loudly if the pin logic, voice parsing or task loop breaks."""
import os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "scripts"), os.path.join(HERE, "simulations")]

import drive, sim
from robot import Brain, OBJECTS

# pin mapping: forward = dir LOW, duty = speed; reverse = dir HIGH, duty inverted; capped
assert drive.to_pins(0) == (0, 0)
assert drive.to_pins(1) == (0, drive.MAX_DUTY)
assert drive.to_pins(-1) == (1, 100 - drive.MAX_DUTY)
assert drive.to_pins(-0.5) == (1, 100 - 0.5 * drive.MAX_DUTY)

# STBY low stops the tracks whatever the PWM says
g = drive.FakeGPIO(); t = drive.Tracks(g); t.set(1, 1)
assert sim.track_speed(g, drive.LEFT_PWM, drive.LEFT_DIR) > 0
t.set(-1, -1); assert sim.track_speed(g, drive.LEFT_PWM, drive.LEFT_DIR) < 0
t.estop(); assert sim.track_speed(g, drive.LEFT_PWM, drive.LEFT_DIR) == 0
# track speed pins are plain GPIO (16, 18), servos have the hardware PWM pins (15, 32, 33): no pin used twice
import time, arm
used = [drive.LEFT_PWM, drive.LEFT_DIR, drive.RIGHT_PWM, drive.RIGHT_DIR, drive.STBY] + list(arm.PIN.values())
assert len(used) == len(set(used)) and set(arm.PIN.values()) == {15, 32, 33}
# software PWM on a fake pin: 0% stays low, 100% stays high, 50% toggles
for duty, seen_ok in ((0, {0}), (100, {1}), (50, {0, 1})):
    fg = drive.FakeGPIO(); sp = drive.SoftPWM(fg, (16,), 100); sp.channel(16).ChangeDutyCycle(duty)
    time.sleep(0.03)  # let one cycle pass
    seen = set(); t_end = time.monotonic() + 0.15
    while time.monotonic() < t_end:
        seen.add(fg.level[16]); time.sleep(0.0007)
    sp.close()
    assert seen == seen_ok, (duty, seen)

# voice: object word only counts after the wake word; "stop" resets
b = Brain(); b.hear("ball"); assert b.state == "IDLE"
b.hear("robot"); b.hear("ball"); assert (b.state, b.target) == ("SEARCH", "ball")
b.hear("stop"); assert b.state == "IDLE" and b.step(None) == (0, 0)

# end to end: every object reached in most random layouts
for obj in OBJECTS:
    wins = sum(sim.run(obj, s)[0] for s in range(50))
    assert wins >= 45, (obj, wins)
# blind finish (drives the last bit without seeing the part): still parks where the arm reaches
for obj in ("sensor", "joystick"):
    wins = sum(sim.run(obj, s, blind=True)[0] for s in range(50))
    print("blind", obj, wins)
    assert wins >= 35, (obj, wins)
b = Brain(0.1); b.hear("robot"); b.hear("sensor"); b.state = "BLIND"; b.dist = 0.35
assert b.step(None)[0] > 0
b.hear("stop"); assert b.state == "IDLE" and b.step(None) == (0, 0) and b.blind == 0.1
# arm driver: IK lands where asked; every planned pose is inside the DOF limits (also at +-2 cm parking error)
import math, arm, arm_sim
from arm import GRIPS
for z in (0.03, 0.08):
    s = arm.shoulder_at(z)
    assert abs(arm.SHOULDER_H - arm.REACH * math.sin(s) - z) < 1e-9
for obj in GRIPS:
    for _, s, c in arm.plan(obj):
        for j, v in (("shoulder", s), ("claw", c)):
            lo, hi = arm.DOF[j][2]
            assert lo <= math.degrees(v) <= hi, (obj, j, math.degrees(v))
# servo output: pulses clamp to the joint range, shapes really index different grips
assert arm.pulse_us("shoulder", -500) == arm.pulse_us("shoulder", arm.DOF["shoulder"][2][0])
assert 500 <= arm.pulse_us("claw", 30) <= 2500
# wrist (measured Dec 10): claw servo up (picks) at 767 us, down (driving) at 2500 us, both inside the DOF range
assert abs(arm.pulse_us("wrist_roll", math.degrees(arm.ROLL_HOLD)) - 767) < 2
assert abs(arm.pulse_us("wrist_roll", math.degrees(arm.ROLL_HOLD)) - 767) < 2  # claw servo up (Dec 10 calibration)
lo, hi = arm.DOF["wrist_roll"][2]
assert lo <= math.degrees(arm.ROLL_HOLD) <= hi and lo <= math.degrees(arm.ROLL_DRIVE) <= hi
pwm = arm.FakePCA(); a = arm.Arm(pwm); pulses = {}
for obj in GRIPS:
    a.set(*arm.plan(obj)[4][1:])  # claw closed on the object
    pulses[obj] = dict(pwm.us)
assert len({tuple(p.values()) for p in pulses.values()}) == len(GRIPS)  # every shape gets its own grip
assert {p[arm.CHANNEL["wrist_roll"]] for p in pulses.values()} == {arm.pulse_us("wrist_roll", math.degrees(arm.ROLL_HOLD))}
assert arm.at([(0, 0, 0), (2, 2, 4)], 1) == (1, 2)
# grasp: each shape's grip holds the object through the lift and a 2 s hold in MuJoCo
for obj in GRIPS:
    assert arm_sim.run(obj)[0], obj
# camera detector on synthetic frames: floor learned, shape (not colour) names the object, distance scales
# with size, bearing sign, objects touching the image edge skipped
import numpy as np, cv2, vision, main
def frame_with(kind, colour, cx, cy, r):
    f = np.full((480, 640, 3), (150, 160, 155), np.uint8)  # plain floor
    f = np.clip(f + np.random.default_rng(0).integers(-4, 5, f.shape), 0, 255).astype(np.uint8)  # floor speckle
    if kind == "square":
        cv2.rectangle(f, (cx - r, cy - r), (cx + r, cy + r), colour, -1)
    elif kind == "tall":
        cv2.rectangle(f, (cx - r * 2 // 3, cy - r), (cx + r * 2 // 3, cy + r), colour, -1)  # 2:3 -> height/width 1.5
    else:
        cv2.circle(f, (cx, cy), r, colour, -1)
    return f
det = vision.Detector({"floor": vision.learn_floor(frame_with("none", (0, 0, 0), 0, 0, 0))})
for shape, kind, colour in (("ball", "circle", (0, 120, 255)), ("cube", "square", (0, 120, 255)), ("cylinder", "tall", (0, 120, 255))):
    assert det.learn_k(frame_with(kind, colour, 320, 300, 60), shape), shape  # same colour for all: shape decides
b, d, _ = det.find(frame_with("circle", (200, 50, 50), 320, 300, 30), "ball")  # half the size -> twice as far, any colour
assert abs(d - 2 * vision.CAL_DIST) < 0.02 and abs(b) < 0.01, (b, d)
assert det.find(frame_with("circle", (0, 120, 255), 100, 300, 60), "ball")[0] > 0  # left of centre -> +ve bearing
for kind, shape in (("circle", "ball"), ("square", "cube"), ("tall", "cylinder")):
    for other in ("ball", "cube", "cylinder"):
        hit = det.find(frame_with(kind, (60, 200, 60), 320, 300, 60), other)
        assert (hit is not None) == (other == shape), (kind, other)  # only the matching shape name finds it
assert abs(det.find(frame_with("square", (30, 30, 200), 320, 300, 60), "cube")[1] - vision.CAL_DIST) < 0.01
assert det.find(frame_with("circle", (0, 120, 255), 580, 300, 60), "ball") is None  # cut by the image edge: skipped
# YOLO detector wrapper (fake model, no weights needed): finds by class name, ignores other classes, same distance maths
scene = {"boxes": [("servo", 0.9, (300, 200, 40, 40)), ("buzzer", 0.9, (100, 200, 40, 40))]}
yd = vision.YoloDetector(lambda frame: [o for o in scene["boxes"] if o[0] in ("servo", "motor", "jumper", "sensor")], cal={})
blank = np.zeros((480, 640, 3), np.uint8)
assert yd.learn_k(blank, "servo")  # servo box is 40 px tall at CAL_DIST
scene["boxes"] = [("servo", 0.9, (300, 220, 20, 20))]  # half as tall -> twice as far, dead ahead
b, d, _ = yd.find(blank, "servo")
assert abs(d - 2 * vision.CAL_DIST) < 1e-6 and abs(b) < 0.02, (b, d)
assert yd.find(blank, "motor") is None
scene["boxes"] = [("servo", 0.9, (0, 220, 40, 40))]  # touches the image edge: skipped
assert yd.find(blank, "servo") is None
assert vision.RUNTIME["Wire"] == "jumper"
# ground calibration: rows made from a known camera come back as that camera, and the box's bottom gives the distance
true = {"h": 0.12, "tilt": math.radians(25)}
row = lambda d: 240 + 320 / math.tan(vision.HFOV / 2) * math.tan(math.atan2(true["h"], d) - true["tilt"])
g = vision.fit_ground([(d, row(d)) for d in (0.15, 0.2, 0.3, 0.45)], 640, 480)
assert abs(g["h"] - 0.12) < 0.003 and abs(g["tilt"] - true["tilt"]) < 0.01, g
yd.cal = {"ground": g}
scene["boxes"] = [("sensor", 0.9, (300, int(row(0.25)) - 30, 40, 30))]
b, d, _ = yd.find(blank, "sensor")
assert abs(d - 0.25 - vision.HALF["sensor"]) < 0.01 and abs(b) < 0.01, (b, d)
scene["boxes"] = [("sensor", 0.9, (100, int(row(0.25)) - 30, 40, 30))]
assert yd.find(blank, "sensor")[0] > 0.2  # left of centre -> +ve bearing
b, d = main.to_chassis(0.0, 0.2)
assert abs(d - math.hypot(0.2 + main.CAM_X, main.CAM_Y)) < 1e-9 and abs(b - math.atan2(main.CAM_Y, 0.2 + main.CAM_X)) < 1e-9
# camera ahead of centre adds its offset; CAM_Y (+ve = camera left of the claw line) shifts the aim
# full mission in MuJoCo: search, drive, park, pick. Ball only tolerates +-5 mm of distance error,
# so it misses ~1 in 15 (2 of these 10 seeds); a drop below 8/10 means something broke.
import mission_sim
for obj in GRIPS:
    wins = sum(mission_sim.mission(obj, s)[0] for s in range(10))
    assert wins >= 8, (obj, wins)
print("all checks passed")
