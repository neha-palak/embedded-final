"""Task logic, shared by the sim and the real robot.

hear() takes keyword-spotting labels (what the Edge Impulse model will output).
step() takes one detection of the target -- (bearing rad, +ve = left; distance m from the chassis centre)
or None -- and returns track speeds (left, right) in -1..1. When the camera is mounted, convert its
readings to chassis-centre distance and bearing before calling step().
"""
import math

import arm

WAKE = "robot"
OBJECTS = ("ball", "cube", "cylinder")
ALIGN = 0.05        # rad: the arm can't turn, so the object must be dead ahead (~1 cm off at 20 cm) before picking
SETTLE_READS = 10  # readings averaged while parked (0.5 s at 20 Hz) before the arm moves
LOST_LIMIT = 20    # steps without a detection before going back to searching
SPIN_STEPS, CREEP_STEPS = 120, 20  # at 20 Hz: ~6 s spin (about one turn in sim), 1 s creep; retune on the real base



def clamp(x):
    return max(-1.0, min(1.0, x))


class Brain:
    def __init__(self):
        self.state, self.target, self.grip, self.lost, self.awake = "IDLE", None, None, 0, False
        self.cycle, self.filt, self.reads, self.dist = 1, None, [], None

    def hear(self, word):
        if word == "stop":
            self.__init__()
        elif word == WAKE:
            self.awake = True
        elif self.awake and word in OBJECTS:
            self.state, self.target, self.awake, self.lost = "SEARCH", word, False, 0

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
                if self.lost > LOST_LIMIT:
                    self.state = "SEARCH"
                return 0.0, 0.0
            self.lost = 0
            # smooth the detector (exponential average): a single noisy reading mustn't trigger the stop
            f = self.filt = det if self.filt is None else tuple(0.6 * a + 0.4 * b for a, b in zip(self.filt, det))
            bearing, dist = f
            stop = arm.stop_distance(self.target)  # depends on the shape: arm.GRIPS
            turn = 1.2 * bearing
            if dist < stop - 0.02:  # too close for the arm: back off (steering still lines it up)
                return clamp(-0.3 - turn), clamp(-0.3 + turn)
            if dist <= stop:
                if abs(bearing) <= ALIGN:
                    self.state, self.reads = "SETTLE", []
                    return 0.0, 0.0
                t = math.copysign(max(abs(turn), 0.2), bearing)  # close enough: turn in place to line up the arm
                return -t, t
            fwd = 0.0 if abs(bearing) > 0.4 else min(0.6, 0.2 + (dist - stop))  # face it first, slow on arrival
            return clamp(fwd - turn), clamp(fwd + turn)
        if self.state == "SETTLE":
            # parked: stand still and average fresh readings, so the arm reaches the right distance.
            # (the running average lags while moving, e.g. ~2 cm after backing off)
            if det:
                self.reads.append(det[1])
            if len(self.reads) >= SETTLE_READS:
                self.dist = sum(self.reads) / len(self.reads)
                self.state, self.grip = "DONE", arm.GRIPS[self.target]
        return 0.0, 0.0
