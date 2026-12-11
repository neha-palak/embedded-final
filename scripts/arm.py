"""Arm + gripper driver (runs on the Jetson): the system's DOF, arm geometry, shape-indexed grips, servo output.

python3 arm.py             # print the DOF table and the grip for each shape
python3 arm.py test        # servo test: each joint in turn, slowly, printing what should happen
python3 arm.py pick cube   # run a pick on the servos (off the Jetson it prints the pulses instead)

Servos (Dec 8 wiring): straight on the Jetson's three hardware PWM header pins, shoulder 15, wrist roll 32, claw 33
(JetsonServos; needs hardware/motor_drv8833.dts installed). Those PWM blocks can't run slower than ~195 Hz, so the
pulses repeat at 200 Hz instead of 50; position depends only on the pulse width. A PCA9685 board on I2C (pins 3/5,
bus 7, address 0x40) is still supported and used first if one answers. Off the Jetson the pulses are printed.

Measured (Dec 6, photos IMG_8585/8586): the arm is one rigid 16 cm link that swings from straight up to
about 30 deg below level, plus a wrist that rolls the claw (servo 2, turns 360 deg) and the claw. Pivot height/position and the claw's finger lengths are still guesses;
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
    "shoulder":     ("servo 1, Jetson pin 15", "revolute, pitch", (-54, 30), "deg",
                     "swing the whole arm: 0 = level, -54 = highest the servo goes, 18 = stowed, 30 = max down, fingertips on the floor"),
    "wrist_roll":   ("servo 2, Jetson pin 32", "revolute, roll about the arm", (0, 185), "deg",
                     "turn the claw about the arm's axis: 0 = claw servo up (picks: fingertips reach the floor), 185 = servo down (driving: camera view clear)"),
    "claw":         ("servo 3, Jetson pin 33", "revolute -> 2 geared fingers", (0, 70), "deg closed",
                     "open / close the gripper"),
}
DOF_NOTES = """\
- Base: its pose has 3 DOF (x, y, heading) but only 2 are controlled (forward speed, turn rate).
  Tracks can't slide sideways (non-holonomic), so a sideways error is fixed by turning and driving.
- Arm: 2 DOF.
  - Shoulder pitch: a rigid 16 cm link swinging in the vertical plane through the robot's centreline.
    Height and reach are tied together: the claw reaches the floor at one distance only, so the BASE does
    the reaching (parks at stop_distance) and the arm just swings down. Claw tilt = shoulder angle.
  - Wrist roll: servo 2 turns the claw about the arm's own axis (up to 360 deg). It changes which way the
    fingers close, not where the claw is, so it doesn't add reach. Picks hold it at ROLL_HOLD.
- No arm yaw: the base turn points the arm, so the object must be dead ahead before a pick.
- Gripper: 1 DOF, both fingers geared to one servo.
- Total: 5 actuated DOF (2 motors + shoulder + wrist roll + claw): 2 move the base, 2 move the arm, 1 grips."""

# ---------------- Geometry (m) ----------------
SHOULDER_X, SHOULDER_H = 0.08, 0.085  # pivot: ahead of the chassis centre (guess), above the floor: 8.5 cm from the
#   fingertips touching the floor at exactly the +30 deg limit (ARM_LEN * sin 30 deg, claw servo on top at ROLL_HOLD)
ARM_LEN = 0.17    # pivot (shoulder shaft centre) -> fingertips, measured Dec 10 (the earlier 16 cm was from the servo's edge)
TIP = 0.066       # claw servo axle -> fingertips (guess)
GRIP = 0.045      # claw servo axle -> middle of the fingers (guess)
REACH = ARM_LEN - TIP + GRIP  # pivot -> middle of the fingers
CLEAR = 0.0  # shoulder (rad) for the blind finish: arm level, claw ~8 cm up, so it passes over the part
REST = math.radians(18)  # stowed while driving (Dec 10): forward, 18 deg below level, fingertips ~3 cm above the floor,
#   below the camera's view (an arm pointing up blocks the lens; the servo only reaches 54 deg up anyway)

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
    "servo":    dict(height=0.0165, aim=-0.02, close=65, why="SG90 standing on its base, gripped across its 12 mm width (holds about -10..+10 mm)"),
    "motor":    dict(height=0.0165, aim=-0.0175, close=60, why="TT gear motor lying with its long axis toward the robot (holds about -32..+32 mm)"),
    "sensor":   dict(height=0.0165, aim=-0.015, close=55, why="HC-SR04 lying flat, gripped across its 20 mm width (holds about -20..+20 mm)"),
    # Dec 9 flat demo parts: lowest grip, 0.5 mm above the +30 deg shoulder limit (1.05 cm, fingertips on the floor)
    "lcd":      dict(height=0.011, aim=-0.015, close=60, why="LCD 16x2 lying flat, LONG SIDE POINTING AT THE ROBOT (side-on it is 80 mm, too wide): gripped across its 36 mm (missions 10/10)"),
    "matrix":   dict(height=0.011, aim=-0.02, close=55, why="8x8 LED matrix lying flat, square to the robot (turned 45 deg it is 45 mm, too wide): gripped across its 32 mm (missions 9/10)"),
    "joystick": dict(height=0.0165, aim=-0.0175, close=52, why="KY-023 thumbstick module standing on its board, gripped across its 26 mm width (size guessed, box in the sim)"),
    # Dec 11 toys (parts.pt): SIZES GUESSED (30 mm wide, 40 mm tall, soft): measure them and update arm_sim.SHAPES
    "duck":      dict(height=0.0275, aim=-0.015, close=65, why="rubber duck (base 3 cm, 3.5 cm tall) FACING THE ROBOT, gripped by its 1-1.5 cm head: the 3 cm body leaves only 5 mm a side in the 4 cm claw"),
    "bulbasaur": dict(height=0.019, aim=-0.015, close=62, why="Bulbasaur figure (3.5 cm tall, 2-2.5 cm wide, measured Dec 11), gripped across its body 2 cm up"),
    "charizard": dict(height=0.021, aim=-0.01, close=58, why="Charizard figure, gripped across its body 2 cm up (size guessed)"),
    # one-digit 7-segment (19x12.5x8 mm) tried in the sim: no closure holds it, too small and flat: recognise-only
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


def plan(shape, close=None, start=REST):
    """Keyframes (t s, shoulder rad, claw closure rad) for one pick: swing over, lower, close, lift, hold 2 s."""
    p = poses(shape)
    p["rest"] = start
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
CHANNEL = {"shoulder": 0, "wrist_roll": 1, "claw": 2}  # output channel per joint (PCA9685 channel numbers)
PIN = {0: 15, 1: 32, 2: 33}  # channel -> Jetson header pin when the servos are wired straight to the Jetson
SERVO_HZ = 200  # Jetson PWM pins can't go below ~195 Hz
# servo angle = offset + sign * joint angle (deg). Calibration knobs: command each joint to 0 and adjust
# until the shoulder is level, the claw open and the fingers close the way they do in the sim (roll).
# wrist_roll (Dec 10): about 213 deg over 500-2500 us, not 360; claw servo up (roll 0) at 767 us, down at 2500 us (185 deg)
# shoulder 54: after the Dec 10 remount the arm is level at the old -66 deg = 1100 us; 500 us is then 54 deg above level
CAL = {"shoulder": (54, 1), "wrist_roll": (28.5, 1), "claw": (20, 1)}
SPAN = {"shoulder": 180, "wrist_roll": 213.5, "claw": 180}  # servo degrees from PULSE_US[0] to PULSE_US[1]
ROLL_HOLD = 0.0  # wrist roll (rad) for every pick: claw servo up, the fingers' orientation the grips were tuned for
ROLL_DRIVE = ROLL_HOLD  # wrist roll in the default pose (driving, searching). Dec 11: the camera rides on the claw, so
# drive at the pick angle: the wrist never turns, the view stays the same into the pick. (Was 185 deg = servo down = 2500 us,
# to keep the claw servo out of the old fixed camera's view.)
WRIST_TURN_S = 1.0  # time the wrist gets to turn between ROLL_DRIVE and ROLL_HOLD before the arm moves on
PULSE_US = (500, 2500)  # pulse at each servo's 0 deg and SPAN; check the servo's datasheet
OSC_HZ = 25e6  # PCA9685 clock. Many boards run a few % fast (~26-27 MHz): scope the pulse and adjust


def pulse_us(joint, deg):
    """Joint angle (deg) -> servo pulse (us), clamped to the joint's DOF range."""
    lo, hi = DOF[joint][2]
    off, sign = CAL[joint]
    span = SPAN[joint]
    servo = off + sign * max(lo, min(hi, deg))
    return PULSE_US[0] + (PULSE_US[1] - PULSE_US[0]) * max(0.0, min(span, servo)) / span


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

    def off(self, ch):
        """No pulse at all (full-OFF bit): the servo goes limp."""
        self.bus.write_i2c_block_data(self.addr, 0x06 + 4 * ch, [0, 0, 0, 0x10])


class JetsonServos:
    """Servos on the Jetson's hardware PWM pins (PIN), same interface as PCA9685. A pin sends no pulse until set."""
    def __init__(self, pins=PIN, hz=SERVO_HZ):
        import Jetson.GPIO as GPIO  # ImportError off the Jetson
        GPIO.setwarnings(False)
        GPIO.setmode(GPIO.BOARD)
        self.period_us = 1e6 / hz
        self.pwm = {ch: GPIO.PWM(pin, hz) for ch, pin in pins.items()}  # no GPIO.setup() first (see drive.py)
        for p in self.pwm.values():
            p.start(0)

    def set_us(self, ch, us):
        self.pwm[ch].ChangeDutyCycle(100 * us / self.period_us)

    def off(self, ch):
        self.pwm[ch].ChangeDutyCycle(0)


class FakePCA:
    """Stands in off the Jetson: remembers (and optionally prints) the last pulse per channel."""
    def __init__(self, verbose=False):
        self.us, self.verbose = {}, verbose

    def set_us(self, ch, us):
        if self.verbose and round(self.us.get(ch, -1)) != round(us):
            print(f"[pwm] ch {ch}: {us:.0f} us")
        self.us[ch] = us

    def off(self, ch):
        if self.verbose:
            print(f"[pwm] ch {ch}: off")
        self.us.pop(ch, None)


class Arm:
    def __init__(self, pwm=None):
        if pwm is None:
            for out in (PCA9685, JetsonServos):  # a PCA9685 board if one answers, else the Jetson's PWM pins
                try:
                    pwm = out()
                    break
                except (ImportError, OSError):
                    pass
            else:
                pwm = FakePCA(verbose=True)
        self.pwm = pwm

    def set(self, shoulder, closure, roll=ROLL_HOLD):
        """Joint targets in rad. Pick plans leave roll at ROLL_HOLD."""
        for joint, v in (("shoulder", shoulder), ("wrist_roll", roll), ("claw", closure)):
            self.pwm.set_us(CHANNEL[joint], pulse_us(joint, math.degrees(v)))

    def run(self, keys, hz=50):
        """Play keyframes, sending interpolated targets at hz (servos jump if sent big steps)."""
        t0 = time.monotonic()
        while (t := time.monotonic() - t0) < keys[-1][0]:
            self.set(*at(keys, t))
            time.sleep(1 / hz)
        self.set(*keys[-1][1:])

    def stow(self):
        """Arm at REST, claw servo up, claw OPEN (the start of a pick)."""
        self.set(REST, 0)

    def park(self):
        """Default pose (start-up, driving, panel's Default): arm at REST, claw servo down (camera clear), claw closed."""
        self.set(REST, math.radians(DOF["claw"][2][1]), ROLL_DRIVE)

    def drop(self):
        """Open the claw at REST (drops what it holds) and wait for it to open."""
        self.set(REST, 0)
        time.sleep(WRIST_TURN_S)

    def release(self, back=None):
        """Drop what the claw holds, back away (back(): drives the base ~15 cm back, so the closing claw doesn't grab
        the part again), then the default pose."""
        self.drop()
        if back:
            back()
        self.park()

    def clear(self):
        """Lift the claw over the part (REST -> CLEAR), claw servo turning up, before the blind finish."""
        c = math.radians(DOF["claw"][2][1])
        self.run([(0, REST, c), (0.8, CLEAR, c)])

    def pick(self, shape, start=REST):
        """The gripper, indexed by shape: grip height, aim and closure all come from GRIPS[shape].
        First the wrist turns the claw servo up (arm still at REST, claw still closed), then the pick plan runs."""
        self.set(start, math.radians(DOF["claw"][2][1]))
        if ROLL_DRIVE != ROLL_HOLD:
            time.sleep(WRIST_TURN_S)
        self.run(plan(shape, start=start))


BACKEND_MSG = {"PCA9685": "servos on the PCA9685 board: they will move",
               "JetsonServos": "servos on Jetson pins 15 (shoulder), 32 (wrist roll), 33 (claw): they will move",
               "FakePCA": "no servo output found (not on the Jetson?): printing pulses only"}


def test(a):
    """Servo test, like `python3 drive.py` for the tracks: each joint moves on its own, slowly, and the line
    printed first says what you should see. Angles are small so a wrong CAL can't drive anything into a stop."""
    rest, hold = math.degrees(REST), math.degrees(ROLL_HOLD)
    pose = [rest, 0.0, hold]  # shoulder, claw closure, roll (deg)

    def go(what, shoulder=None, claw=None, roll=None, secs=1.5):
        print(what)
        start, end = list(pose), [v if v is not None else p for v, p in zip((shoulder, claw, roll), pose)]
        n = int(secs * 50)
        for i in range(1, n + 1):  # 50 Hz ramp: servos jump at full speed if sent one big step
            s, c, r = (p0 + (p1 - p0) * i / n for p0, p1 in zip(start, end))
            a.set(math.radians(s), math.radians(c), math.radians(r))
            time.sleep(0.02)
        pose[:] = end
        time.sleep(1.0)

    print(BACKEND_MSG[type(a.pwm).__name__])
    print("stow: arm straight up, claw open (first command: each servo jumps here from wherever it is)")
    a.stow(); time.sleep(2)
    go("claw closes halfway (35 deg)", claw=35)
    go("claw opens", claw=0)
    go("wrist roll turns 45 deg one way", roll=hold + 45)
    go("wrist roll turns 45 deg the other way", roll=hold - 45, secs=3)
    go("wrist roll back to the middle (if it never stopped turning: continuous-rotation servo, tell Claude)", roll=hold)
    go("shoulder swings forward/down to level (0 deg)", shoulder=0, secs=3)
    go("shoulder back up to stow", shoulder=rest, secs=3)
    print("done: arm stowed, servos still holding. Every move as described? Then run `python3 arm.py pick cube`")


if __name__ == "__main__":
    if sys.argv[1:2] == ["test"]:
        test(Arm())
        sys.exit()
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
