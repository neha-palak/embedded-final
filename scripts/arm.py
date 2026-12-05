"""Arm + gripper driver (runs on the Jetson): the system's DOF, arm geometry, shape-indexed grips, servo output.

python3 arm.py             # print the DOF table and the grip for each shape
python3 arm.py pick cube   # run a pick on the servos (off the Jetson it prints the pulses instead)

Servos hang off a PCA9685 16-channel PWM board on the Jetson's I2C: header pins 3 (SDA) and 5 (SCL),
bus 7 on an Orin Nano dev kit (check with `i2cdetect -y -r 7`; the board answers at 0x40).
If an ESP32 drives the servos instead, only the PCA9685 class changes.

Lengths are guesses until the arm is measured; after measuring, update them, run `python3 arm_sim.py`
and `python3 test_robot.py`.
"""
import math, sys, time

# ---------------- Degrees of freedom ----------------
# joint: (actuator, type, (min, max), unit, what it does). Arm angles: 0 = level/straight, +ve = down.
DOF = {
    "base_forward": ("2 TT motors on the DRV8833 (drive.py)", "planar, skid-steer", (-0.3, 0.3), "m/s",
                     "drive forward / back"),
    "base_turn":    ("same 2 motors, opposite directions", "planar, skid-steer", (-3.2, 3.2), "rad/s",
                     "turn on the spot"),
    "shoulder":     ("servo 1, PCA9685 ch 0", "revolute, pitch", (-120, 60), "deg",
                     "raise / lower the upper arm"),
    "elbow":        ("servo 2, PCA9685 ch 1", "revolute, pitch", (0, 180), "deg",
                     "bend the forearm (0 = in line with upper arm)"),
    "claw":         ("servo 3, PCA9685 ch 2", "revolute -> 2 geared fingers", (0, 70), "deg closed",
                     "open / close the gripper"),
}
DOF_NOTES = """\
- Base: its pose has 3 DOF (x, y, heading) but only 2 are controlled (forward speed, turn rate).
  Tracks can't slide sideways (non-holonomic), so a sideways error is fixed by turning and driving.
- Arm: 2 DOF, both pitch joints in the vertical plane through the robot's centreline. They set the
  claw's reach and height. There is no wrist, so the claw's tilt (= shoulder + elbow) isn't independent.
- No arm yaw: the base turn points the arm, so the object must be dead ahead before a pick.
- Gripper: 1 DOF, both fingers geared to one servo.
- Total: 5 actuated DOF (2 motors + 3 servos) = 4 to position the claw + 1 to grip. Reach is redundant
  (base or arm): the base parks roughly, the arm takes up the last few cm."""

# ---------------- Geometry (m) ----------------
SHOULDER_X, SHOULDER_H = 0.08, 0.07  # shoulder pivot: ahead of the chassis centre, above the floor
UPPER = 0.09      # shoulder -> elbow (servo 1 -> servo 2 axles)
FORE = 0.09       # elbow -> claw servo
GRIP = 0.045      # claw servo -> middle of the fingers (claw in line with the forearm)
REACH = FORE + GRIP
GRASP_SHOULDER = math.radians(-60)  # upper arm 60 deg up at grasp: forearm comes down steeply
REST = (math.radians(-80), math.radians(115))  # stowed: claw up and clear of the floor while driving

# ---------------- Gripper, indexed by shape ----------------
# height: grip height (m); aim: added to the reach (m), centred in the range where the object still holds
# (arm_sim sweeps); close: claw closure (deg from open). All hold from 45 deg in sim; ball gets the gentlest
# squeeze that works as well as harder ones. Missions: ball 29/30, cube 30/30, cylinder 28/30. Re-measure on the arm.
GRIPS = {
    "ball":     dict(height=0.025, aim=0.005, close=50,
                     why="grip at the equator; aim long: short of it the ball squeezes out (holds 0..+1 cm)"),
    "cube":     dict(height=0.025, aim=-0.005, close=55,
                     why="flat faces, most forgiving (holds -2..+1 cm)"),
    "cylinder": dict(height=0.045, aim=-0.0075, close=55,
                     why="grip near the top so the claw body clears it (holds -2..+0.5 cm)"),
}


def ik(r, z):
    """(shoulder, elbow) in rad putting the grip centre r ahead of the shoulder at height z (elbow-up)."""
    dx, dz = r, z - SHOULDER_H
    c = (dx * dx + dz * dz - UPPER ** 2 - REACH ** 2) / (2 * UPPER * REACH)
    g = -math.acos(max(-1.0, min(1.0, c)))
    th = math.atan2(dz, dx) - math.atan2(REACH * math.sin(g), UPPER + REACH * math.cos(g))
    return -th, -g


def grasp_reach(shape):
    """How far ahead of the shoulder the object should be, with the shoulder at GRASP_SHOULDER."""
    a = GRASP_SHOULDER
    phi = math.asin((SHOULDER_H - GRIPS[shape]["height"] - UPPER * math.sin(a)) / REACH)
    return UPPER * math.cos(a) + REACH * math.cos(phi)


def stop_distance(shape):
    """Object distance ahead of the chassis centre where the base should park."""
    return SHOULDER_X + grasp_reach(shape)


def poses(shape, dist=None):
    """(shoulder, elbow) for rest / above / grasp / lift. dist: measured object distance from the
    chassis centre; the arm reaches for where the object really is, not where it should have been."""
    g = GRIPS[shape]
    r = (dist - SHOULDER_X if dist else grasp_reach(shape)) + g["aim"]
    above = ik(r, g["height"] + 0.05)
    # lift = straight back up 5 cm: swinging just the elbow drags the object along the floor first
    return {"rest": REST, "above": above, "grasp": ik(r, g["height"]), "lift": above}


def plan(shape, dist=None, close=None):
    """Keyframes (t s, shoulder rad, elbow rad, claw closure rad) for one pick:
    reach over, lower, close, lift, hold 2 s."""
    p = poses(shape, dist)
    c = math.radians(GRIPS[shape]["close"] if close is None else close)
    return [(0, *p["rest"], 0), (0.5, *p["rest"], 0), (1.5, *p["above"], 0), (2.5, *p["grasp"], 0),
            (3.0, *p["grasp"], c), (4.0, *p["lift"], c), (6.0, *p["lift"], c)]


def at(keys, t):
    """Joint targets at time t, linearly between keyframes."""
    for k0, k1 in zip(keys, keys[1:]):
        if t <= k1[0]:
            u = (t - k0[0]) / (k1[0] - k0[0])
            return tuple(a + u * (b - a) for a, b in zip(k0[1:], k1[1:]))
    return tuple(keys[-1][1:])


# ---------------- Servo output ----------------
CHANNEL = {"shoulder": 0, "elbow": 1, "claw": 2}
# servo angle (0-180) = offset + sign * joint angle (deg). Calibration knobs: set on Monday by commanding
# each joint to 0 and adjusting until it's level / straight / open.
CAL = {"shoulder": (120, 1), "elbow": (0, 1), "claw": (20, 1)}
PULSE_US = (500, 2500)  # pulse at servo 0 and 180 deg; check the servo's datasheet
OSC_HZ = 25e6  # PCA9685 clock. Many boards run a few % fast (~26-27 MHz): scope the pulse and adjust


def pulse_us(joint, deg):
    """Joint angle (deg) -> servo pulse (us), clamped to the joint's DOF range."""
    lo, hi = DOF[joint][2]
    off, sign = CAL[joint]
    servo = off + sign * max(lo, min(hi, deg))
    return PULSE_US[0] + (PULSE_US[1] - PULSE_US[0]) * max(0.0, min(180.0, servo)) / 180


class PCA9685:
    def __init__(self, bus=7, addr=0x40, hz=50):
        from smbus2 import SMBus  # pip install smbus2 (on the Jetson)
        self.bus, self.addr, self.hz = SMBus(bus), addr, hz
        self.bus.write_byte_data(addr, 0x00, 0x10)  # MODE1: sleep, needed to set the prescaler
        self.bus.write_byte_data(addr, 0xFE, round(OSC_HZ / (4096 * hz)) - 1)  # PRESCALE -> 50 Hz
        self.bus.write_byte_data(addr, 0x00, 0x20)  # wake, register auto-increment
        time.sleep(0.005)

    def set_us(self, ch, us):
        off = round(us * 4096 * self.hz / 1e6)
        self.bus.write_i2c_block_data(self.addr, 0x06 + 4 * ch, [0, 0, off & 0xFF, off >> 8])


class FakePCA:
    """Stands in off the Jetson: remembers (and optionally prints) the last pulse per channel."""
    def __init__(self, verbose=False):
        self.us, self.verbose = {}, verbose

    def set_us(self, ch, us):
        if self.verbose and round(self.us.get(ch, -1)) != round(us):
            print(f"[pwm] ch {ch}: {us:.0f} us")
        self.us[ch] = us


class Arm:
    def __init__(self, pwm=None):
        if pwm is None:
            try:
                pwm = PCA9685()
            except (ImportError, OSError):
                pwm = FakePCA(verbose=True)
        self.pwm = pwm

    def set(self, shoulder, elbow, closure):
        """Joint targets in rad."""
        for joint, v in zip(CHANNEL, (shoulder, elbow, closure)):
            self.pwm.set_us(CHANNEL[joint], pulse_us(joint, math.degrees(v)))

    def run(self, keys, hz=50):
        """Play keyframes, sending interpolated targets at hz (servos jump if sent big steps)."""
        t0 = time.monotonic()
        while (t := time.monotonic() - t0) < keys[-1][0]:
            self.set(*at(keys, t))
            time.sleep(1 / hz)
        self.set(*keys[-1][1:])

    def stow(self):
        self.set(*REST, 0)

    def pick(self, shape, dist=None):
        """The gripper, indexed by shape: grip height, aim and closure all come from GRIPS[shape]."""
        self.run(plan(shape, dist))


if __name__ == "__main__":
    if sys.argv[1:2] == ["pick"]:
        Arm().pick(sys.argv[2] if len(sys.argv) > 2 else "cube")
        sys.exit()
    print(f"{'joint':13s} {'actuator':38s} {'type':30s} range")
    for j, (act, kind, (lo, hi), unit, what) in DOF.items():
        print(f"{j:13s} {act:38s} {kind:30s} {lo:g} .. {hi:g} {unit}  ({what})")
    print("\n" + DOF_NOTES + "\n")
    for s, g in GRIPS.items():
        sh, el = (round(math.degrees(v)) for v in poses(s)["grasp"])
        print(f"{s:9s} park {stop_distance(s) * 100:.1f} cm, grip at {g['height'] * 100:.1f} cm high, "
              f"shoulder {sh}, elbow {el}, claw {g['close']} deg -- {g['why']}")
