"""python3 test_robot.py -- fails loudly if the pin logic, voice parsing or task loop breaks."""
import os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "scripts"), os.path.join(HERE, "simulations")]

import drive, sim
from robot import Brain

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

# voice: object word only counts after the wake word; "stop" resets
b = Brain(); b.hear("ball"); assert b.state == "IDLE"
b.hear("robot"); b.hear("ball"); assert (b.state, b.target) == ("SEARCH", "ball")
b.hear("stop"); assert b.state == "IDLE" and b.step(None) == (0, 0)

# end to end: every object reached in most random layouts
for obj in ("ball", "cube", "cylinder"):
    wins = sum(sim.run(obj, s)[0] for s in range(50))
    assert wins >= 45, (obj, wins)
# arm driver: IK lands where asked; every planned pose is inside the DOF limits (also at +-2 cm parking error)
import math, arm, arm_sim
from arm import GRIPS
for r, z in ((0.12, 0.03), (0.15, 0.08)):
    s, e = arm.ik(r, z)
    assert abs(arm.UPPER * math.cos(s) + arm.REACH * math.cos(s + e) - r) < 1e-9
    assert abs(arm.SHOULDER_H - arm.UPPER * math.sin(s) - arm.REACH * math.sin(s + e) - z) < 1e-9
for obj in GRIPS:
    for err in (-0.02, 0, 0.02):
        for _, s, e, c in arm.plan(obj, arm.stop_distance(obj) + err):
            for j, v in (("shoulder", s), ("elbow", e), ("claw", c)):
                lo, hi = arm.DOF[j][2]
                assert lo <= math.degrees(v) <= hi, (obj, err, j, math.degrees(v))
# servo output: pulses clamp to the joint range, shapes really index different grips
assert arm.pulse_us("shoulder", -500) == arm.pulse_us("shoulder", arm.DOF["shoulder"][2][0])
assert 500 <= arm.pulse_us("elbow", 90) <= 2500
pwm = arm.FakePCA(); a = arm.Arm(pwm); pulses = {}
for obj in GRIPS:
    a.set(*arm.plan(obj)[4][1:])  # claw closed on the object
    pulses[obj] = dict(pwm.us)
assert len({tuple(p.values()) for p in pulses.values()}) == 3  # three shapes, three different grips
assert arm.at([(0, 0, 0, 0), (2, 2, 4, 6)], 1) == (1, 2, 3)
# grasp: each shape's grip holds the object through the lift and a 2 s hold in MuJoCo
for obj in GRIPS:
    assert arm_sim.run(obj)[0], obj
# camera detector on synthetic frames: learns a colour, distance scales with size, bearing sign, red hue wrap
import numpy as np, cv2, vision, main
def frame_with(colour, cx, cy, r, square=False):
    f = np.full((480, 640, 3), 200, np.uint8)  # grey background
    if square:
        cv2.rectangle(f, (cx - r, cy - r), (cx + r, cy + r), colour, -1)
    else:
        cv2.circle(f, (cx, cy), r, colour, -1)
    return f
orange, red = (0, 120, 255), (20, 20, 220)  # BGR
cal = {"ball": vision.learn(frame_with(orange, 320, 240, 80), (300, 220, 40, 40)),
       "cube": vision.learn(frame_with(red, 320, 240, 80, square=True), (300, 220, 40, 40))}
det = vision.Detector(cal)
b, d, _ = det.find(frame_with(orange, 320, 240, 40), "ball")  # half the size -> twice as far
assert abs(d - 2 * vision.CAL_DIST) < 0.02 and abs(b) < 0.01, (b, d)
assert det.find(frame_with(orange, 100, 240, 60), "ball")[0] > 0  # left of centre -> +ve bearing
assert det.find(frame_with(orange, 320, 240, 60), "cube") is None  # orange isn't the red cube
assert abs(det.find(frame_with(red, 320, 240, 80, square=True), "cube")[1] - vision.CAL_DIST) < 0.01
b, d = main.to_chassis(0.0, 0.2)
assert abs(d - (0.2 + main.CAM_X)) < 1e-9 and b == 0  # camera ahead of centre adds its offset
# full mission in MuJoCo: search, drive, park, pick. Ball only tolerates +-5 mm of distance error,
# so it misses ~1 in 15 (2 of these 10 seeds); a drop below 8/10 means something broke.
import mission_sim
for obj in GRIPS:
    wins = sum(mission_sim.mission(obj, s)[0] for s in range(10))
    assert wins >= 8, (obj, wins)
print("all checks passed")
