"""Arm + gripper driver (runs on the Jetson): the system's DOF, arm geometry, shape-indexed grips, servo output.

python3 arm.py             # print the DOF table and the grip for each shape
python3 arm.py pick cube   # run a pick on the servos (off the Jetson it prints the pulses instead)

Servos hang off a PCA9685 16-channel PWM board on the Jetson's I2C: header pins 3 (SDA) and 5 (SCL),
bus 7 on an Orin Nano dev kit (check with `i2cdetect -y -r 7`; the board answers at 0x40).
If an ESP32 drives the servos instead, only the PCA9685 class changes.

Measured (Dec 6, photos IMG_8585/8586): the arm is one rigid 16 cm link that swings from straight up to
about 30 deg below level, plus the claw. Pivot height/position and the claw's finger lengths are still guesses;
after measuring, update them, run `python3 arm_sim.py` and `python3 test_robot.py`.
"""
import math, sys, time

# ---------------- Degrees of freedom ----------------
# joint: (actuator, type, (min, max), unit, what it does). Arm angles: 0 = level/straight, +ve = down.
DOF = {
    "base_forward": ("2 TT motors on the DRV8833 (drive.py)", "planar, skid-steer", (-0.3, 0.3), "m/s",
                     "drive forward / back"),
    "base_turn":    ("same 2 motors, opposite directions", "planar, skid-steer", (-3.2, 3.2), "rad/s",
                     "turn on the spot"),
    "shoulder":     ("servo 1, PCA9685 ch 0", "revolute, pitch", (-90, 30), "deg",
                     "swing the whole arm: -90 = straight up, 0 = level, 30 = max down (photo 8586)"),
    "claw":         ("servo 3, PCA9685 ch 2", "revolute -> 2 geared fingers", (0, 70), "deg closed",
                     "open / close the gripper"),
}
DOF_NOTES = """\
- Base: its pose has 3 DOF (x, y, heading) but only 2 are controlled (forward speed, turn rate).
  Tracks can't slide sideways (non-holonomic), so a sideways error is fixed by turning and driving.
- Arm: 1 DOF, a rigid 16 cm link pitching in the vertical plane through the robot's centreline. Height
  and reach are tied together: the claw reaches the floor at one distance only, so the BASE does the
  reaching (parks at stop_distance) and the arm just swings down. Claw tilt = shoulder angle.
- Servo 2 (PCA9685 ch 1, between the shoulder and the claw) is not used: it rolls the claw about the arm.
- No arm yaw: the base turn points the arm, so the object must be dead ahead before a pick.
- Gripper: 1 DOF, both fingers geared to one servo.
- Total: 4 actuated DOF (2 motors + shoulder + claw): 2 move the base, 1 swings the arm, 1 grips."""

# ---------------- Geometry (m) ----------------
SHOULDER_X, SHOULDER_H = 0.08, 0.085  # pivot: ahead of the chassis centre (guess), above the floor (deck 5.5 cm + bracket, guess)
ARM_LEN = 0.16    # pivot -> fingertips, measured
TIP = 0.066       # claw servo axle -> fingertips (guess)
GRIP = 0.045      # claw servo axle -> middle of the fingers (guess)
REACH = ARM_LEN - TIP + GRIP  # pivot -> middle of the fingers
REST = math.radians(-80)  # stowed: arm nearly straight up while driving (limit is -90)

# ---------------- Gripper, indexed by shape ----------------
# height: grip height (m); aim: how far past the object's middle the claw lands (m), so the base parks aim
# short of the arm's one reach (stop_distance); centred in the window where the object still holds (arm_sim
# sweeps park error); close: claw closure (deg from open, 50-60 all hold). The arm can't reach further or
# nearer, so the parking error window IS the tolerance. Re-measure on the arm.
GRIPS = {
    "ball":     dict(height=0.025, aim=-0.0175, close=50,
                     why="grip at the equator; narrowest window (holds about -5..+10 mm of parking)"),
    "cube":     dict(height=0.025, aim=-0.02, close=55,
                     why="flat faces, most forgiving (holds about -20..+20 mm of parking)"),
    "cylinder": dict(height=0.045, aim=-0.0125, close=55,
                     why="grip near the top so the claw body clears it (holds about -15..+15 mm)"),
    "servo":    dict(height=0.0165, aim=-0.015, close=65, why="SG90 standing on its base, gripped across its 12 mm width (holds about -10..+10 mm)"),
    "motor":    dict(height=0.0165, aim=-0.0175, close=60, why="TT gear motor lying with its long axis toward the robot (holds about -32..+32 mm)"),
    "sensor":   dict(height=0.0165, aim=-0.015, close=55, why="HC-SR04 lying flat, gripped across its 20 mm width (holds about -20..+20 mm)"),
}


def shoulder_at(z):
    """Shoulder angle (rad, +ve = down) that puts the middle of the fingers z high. Reach follows from it."""
    return math.asin(max(-1.0, min(1.0, (SHOULDER_H - z) / REACH)))


def grasp_reach(shape):
    """How far ahead of the shoulder the object should be at grasp."""
    return REACH * math.cos(shoulder_at(GRIPS[shape]["height"]))


def stop_distance(shape):
    """Object distance ahead of the chassis centre where the base should park (aim: claw lands that far past it)."""
    return SHOULDER_X + grasp_reach(shape) - GRIPS[shape]["aim"]


def poses(shape):
    """Shoulder angle (rad) for rest / above / grasp / lift."""
    h = GRIPS[shape]["height"]
    return {"rest": REST, "above": shoulder_at(h + 0.05), "grasp": shoulder_at(h), "lift": shoulder_at(h + 0.05)}


def plan(shape, close=None):
    """Keyframes (t s, shoulder rad, claw closure rad) for one pick: swing over, lower, close, lift, hold 2 s."""
    p = poses(shape)
    c = math.radians(GRIPS[shape]["close"] if close is None else close)
    return [(0, p["rest"], 0), (0.5, p["rest"], 0), (1.5, p["above"], 0), (2.5, p["grasp"], 0),
            (3.0, p["grasp"], c), (4.0, p["lift"], c), (6.0, p["lift"], c)]


def at(keys, t):
    """Joint targets at time t, linearly between keyframes."""
    for k0, k1 in zip(keys, keys[1:]):
        if t <= k1[0]:
            u = (t - k0[0]) / (k1[0] - k0[0])
            return tuple(a + u * (b - a) for a, b in zip(k0[1:], k1[1:]))
    return tuple(keys[-1][1:])


# ---------------- Servo output ----------------
CHANNEL = {"shoulder": 0, "claw": 2}  # ch 1 (wrist roll servo) unused
# servo angle (0-180) = offset + sign * joint angle (deg). Calibration knobs: set on Monday by commanding
# each joint to 0 and adjusting until it's level / straight / open.
CAL = {"shoulder": (120, 1), "claw": (20, 1)}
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

    def set(self, shoulder, closure):
        """Joint targets in rad."""
        for joint, v in zip(CHANNEL, (shoulder, closure)):
            self.pwm.set_us(CHANNEL[joint], pulse_us(joint, math.degrees(v)))

    def run(self, keys, hz=50):
        """Play keyframes, sending interpolated targets at hz (servos jump if sent big steps)."""
        t0 = time.monotonic()
        while (t := time.monotonic() - t0) < keys[-1][0]:
            self.set(*at(keys, t))
            time.sleep(1 / hz)
        self.set(*keys[-1][1:])

    def stow(self):
        self.set(REST, 0)

    def pick(self, shape):
        """The gripper, indexed by shape: grip height, aim and closure all come from GRIPS[shape]."""
        self.run(plan(shape))


if __name__ == "__main__":
    if sys.argv[1:2] == ["pick"]:
        Arm().pick(sys.argv[2] if len(sys.argv) > 2 else "cube")
        sys.exit()
    print(f"{'joint':13s} {'actuator':38s} {'type':30s} range")
    for j, (act, kind, (lo, hi), unit, what) in DOF.items():
        print(f"{j:13s} {act:38s} {kind:30s} {lo:g} .. {hi:g} {unit}  ({what})")
    print("\n" + DOF_NOTES + "\n")
    for s, g in GRIPS.items():
        sh = round(math.degrees(poses(s)["grasp"]))
        print(f"{s:9s} park {stop_distance(s) * 100:.1f} cm, grip at {g['height'] * 100:.1f} cm high, "
              f"shoulder {sh}, claw {g['close']} deg -- {g['why']}")
