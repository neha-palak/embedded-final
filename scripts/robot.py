"""Task logic, shared by the sim and the real robot.

hear() takes keyword-spotting labels (what the Edge Impulse model will output).
step() takes one detection of the target -- (bearing rad, +ve = left; distance m from the chassis centre)
or None -- and returns track speeds (left, right) in -1..1. When the camera is mounted, convert its
readings to chassis-centre distance and bearing before calling step().
"""
import math, time

import arm

WAKE = "robot"
OBJECTS = tuple(arm.GRIPS)
ALIGN = 0.05        # rad: the arm can't turn, so the object must be dead ahead (~1 cm off at 20 cm) before picking
SETTLE_READS = 10  # readings averaged while parked (0.5 s at 20 Hz) before the arm moves
LOST_LIMIT = 20    # steps without a detection before going back to searching
# Blind finish (Dec 10): the claw hides the floor nearer than ~17 cm from the lens, so the robot can't see a part at its
# parking distance. It settles at LOOK instead, where it can, then drives the rest straight ahead on the clock.
LOOK = 0.40         # m from the chassis centre (Dec 11, camera on the claw 23.5 cm ahead: ~16.5 cm from the lens, part fully in view)
BLIND_ALIGN = 0.03  # rad: tighter than ALIGN, since nothing corrects the aim after LOOK
BLIND_CMD = 0.5     # track command for the blind part; its real speed comes from scripts/creep.py
BLIND_TRIM = 0.12   # real tracks only (console.py / main.py apply it; sims don't): creep left x(1-t), right x(1+t),
#                    plus gyro heading hold (gyro.py). Dec 11: 0.5/0.5 open loop turned 13.4 deg right in 1.8 s;
#                    0.12 + hold: -1.7 deg
BLIND_EXTRA = 0.02  # m added to every blind drive: the last two real runs (Dec 11) both landed 2 cm short
BLIND_BAND = 0.04   # m: with the blind finish, any stop in LOOK - this .. LOOK is fine
COAST = 3           # steps a dropout is driven through on the last command
NEAR_LOST = 0.06    # m: losing the part closer than stop + this means it overshot -> reverse (not search)
SPIN_STEPS, CREEP_STEPS = 120, 20  # at 20 Hz: ~6 s spin (about one turn in sim), 1 s creep; retune on the real base



def clamp(x):
    return max(-1.0, min(1.0, x))


class Brain:
    def __init__(self, blind=None, clock=time.monotonic):
        """blind: m/s the base really moves at BLIND_CMD -> use the blind finish; None -> watch the part all the way in."""
        self.blind, self.clock, self.until = blind, clock, None
        self.state, self.target, self.grip, self.lost, self.awake = "IDLE", None, None, 0, False
        self.cycle, self.filt, self.reads, self.dist = 1, None, [], None
        self.last = None  # last APPROACH drive command (coasted through short dropouts)
        self.aim = 0.0    # bearing left over at SETTLE (the real robot's gyro creep steers it out)

    def hear(self, word):
        if word == "stop":
            self.__init__(self.blind, self.clock)
        elif word == WAKE:
            self.awake = True
        elif self.awake and word in OBJECTS:
            self.state, self.target, self.awake, self.lost = "SEARCH", word, False, 0

    def stop_at(self):
        """Where APPROACH parks: the arm's reach for this shape (arm.GRIPS), or LOOK with the blind finish."""
        stop = arm.stop_distance(self.target)
        return max(stop, LOOK) if self.blind else stop

    def step(self, det):
        if self.state == "SEARCH":
            if det:
                self.state, self.filt = "APPROACH", None
            else:
                # spin ~one full turn, then creep forward to see past camera range, repeat.
                # ponytail: blind creep can hit walls; needs an obstacle sensor or map if arena is cluttered
                # each creep is longer than the last, so the search spirals outward instead of looping
                self.lost += 1
                if self.lost >= SPIN_STEPS + CREEP_STEPS * self.cycle:
                    self.lost, self.cycle = 0, self.cycle + 1
                return (-0.35, 0.35) if self.lost < SPIN_STEPS else (0.5, 0.5)
        if self.state == "APPROACH":
            if det is None:
                self.lost += 1
                near = self.filt and self.filt[1] < self.stop_at() + NEAR_LOST
                if self.blind and self.lost <= COAST and self.last:  # (real robot; the sim's watch-all-the-way runs don't)
                    # a frame or two without the part (motion blur): carry on (stand still near the stop) instead of
                    # stopping dead every time, which shakes the claw camera and loses it again
                    return (0.0, 0.0) if near else self.last
                if near and self.lost <= LOST_LIMIT:
                    # lost it up close (overshot: the part slid under the camera's view): back up a little (at most
                    # LOST_LIMIT steps, ~1 s), then give up rather than reverse forever (e.g. lost sideways)
                    return -0.3, -0.3
                if self.lost > LOST_LIMIT:
                    self.state = "SEARCH"
                return 0.0, 0.0
            self.lost = 0
            # smooth the detector (exponential average): a single noisy reading mustn't trigger the stop
            f = self.filt = det if self.filt is None else tuple(0.6 * a + 0.4 * b for a, b in zip(self.filt, det))
            bearing, dist = f
            stop = self.stop_at()
            turn = 1.2 * bearing
            # too close: back off (steering still lines it up). The blind finish measures the gap again in SETTLE, so
            # it only needs to stop somewhere it can still see the part: a wider band, no back-and-forth hunting
            if dist < stop - (BLIND_BAND if self.blind else 0.02):
                return clamp(-0.3 - turn), clamp(-0.3 + turn)
            if dist <= stop:
                if abs(bearing) <= (BLIND_ALIGN if self.blind else ALIGN):
                    self.state, self.reads, self.aims = "SETTLE", [], []
                    return 0.0, 0.0
                t = math.copysign(max(abs(turn), 0.2), bearing)  # close enough: turn in place to line up the arm
                return -t, t
            fwd = 0.0 if abs(bearing) > 0.4 else min(0.6, 0.2 + (dist - stop))  # face it first, slow on arrival
            self.last = clamp(fwd - turn), clamp(fwd + turn)
            return self.last
        if self.state == "SETTLE":
            # parked: stand still and average fresh readings, so the arm reaches the right distance.
            # (the running average lags while moving, e.g. ~2 cm after backing off)
            if det:
                self.reads.append(det[1])
                self.aims.append(det[0])
                self.lost = 0
            else:
                self.lost += 1
                if self.lost > LOST_LIMIT:  # parked but the part is out of view (real run Dec 11: the turn overshot
                    self.state, self.lost = "APPROACH", 0  # and it stood in SETTLE for good): APPROACH backs up / searches
                    return 0.0, 0.0
            if len(self.reads) >= SETTLE_READS:
                self.dist = sum(self.reads) / len(self.reads)
                aim = self.aim = sorted(self.aims)[len(self.aims) // 2]  # rad left of dead ahead, standing still
                self.until = None
                if self.blind and abs(aim) > 1.5 * BLIND_ALIGN:  # 2.6 deg (was 3.4: a -3.0 deg settle went through)
                    # standing still, it's clearly off to one side (the moving reading lagged): line up again,
                    # since nothing corrects the aim during the blind drive (real run Dec 11: settled 4 deg off)
                    self.state, self.filt, self.lost = "APPROACH", None, 0
                    return 0.0, 0.0
                if self.dist > self.stop_at() + 0.03:
                    # the settled reading says it's further than where APPROACH stopped (part moved, or a bad first
                    # reading): drive closer first, so the blind drive starts from a short, well-calibrated range
                    self.state, self.filt, self.lost = "APPROACH", None, 0
                    return 0.0, 0.0
                if self.blind and self.dist > arm.stop_distance(self.target):
                    self.state = "BLIND"  # main.py lifts the claw clear now; the clock starts on the next step
                else:
                    self.state, self.grip = "DONE", arm.GRIPS[self.target]
                return 0.0, 0.0
        if self.state == "BLIND":
            if self.until is None:
                self.until = self.clock() + (self.dist - arm.stop_distance(self.target) + BLIND_EXTRA) / self.blind
            if self.clock() < self.until:
                return BLIND_CMD, BLIND_CMD
            self.state, self.grip = "DONE", arm.GRIPS[self.target]
        return 0.0, 0.0
