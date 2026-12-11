"""2D sim of the tracked base doing the pick task, driven through the real drive.py pin logic.

python3 sim.py cube          # one run, plots the path
python3 sim.py --trials 200  # success rate over random layouts, all objects
"""
import argparse, math, os, random, sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))  # the robot code the sims run
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "outputs")  # videos and images go here
import drive
import arm
from robot import Brain, BLIND_CMD, OBJECTS

DT = 0.05          # s per control step (20 Hz, roughly a camera frame rate)
VMAX = 0.30        # m/s track speed at 100% motor voltage; measure Monday and update
TRACK_W = 0.15     # m between track centres
SLIP = 0.8         # tracks skid when turning: real yaw rate is lower than ideal
FOV = math.radians(60)
CAM_RANGE = 1.5    # m
NOISE_B, NOISE_D, DROPOUT = 0.03, 0.05, 0.1  # detector noise: bearing (rad), distance (fraction), miss rate


def track_speed(g, pwm, dirpin):
    """Read pin state back into a signed speed -1..1, as the H-bridge would."""
    if g.level[drive.STBY] == 0:
        return 0.0
    d = g.duty[pwm] / 100
    return d if g.level[dirpin] == 0 else -(1 - d)


def detect(pose, obj, rng):
    x, y, th = pose
    dx, dy = obj[0] - x, obj[1] - y
    dist = math.hypot(dx, dy)
    bearing = math.atan2(math.sin(math.atan2(dy, dx) - th), math.cos(math.atan2(dy, dx) - th))
    if abs(bearing) > FOV / 2 or dist > CAM_RANGE or rng.random() < DROPOUT:
        return None
    return bearing + rng.gauss(0, NOISE_B), dist * (1 + rng.gauss(0, NOISE_D))  # range error grows with distance


def run(target, seed=0, max_steps=1200, blind=False):
    rng = random.Random(seed)
    objs = {n: (rng.uniform(-1.2, 1.2), rng.uniform(-1.2, 1.2)) for n in OBJECTS}
    g = drive.FakeGPIO()
    now = [0.0]  # s
    speed = VMAX * BLIND_CMD * drive.MAX_DUTY / 100 if blind else None
    tracks, brain = drive.Tracks(g), Brain(speed, lambda: now[0])
    for w in ("robot", target):
        brain.hear(w)
    x = y = th = 0.0
    path = [(x, y)]
    for step in range(max_steps):
        now[0] = step * DT
        tracks.set(*brain.step(detect((x, y, th), objs[target], rng)))
        if brain.state == "DONE":
            break
        vl = track_speed(g, drive.LEFT_PWM, drive.LEFT_DIR) * VMAX
        vr = track_speed(g, drive.RIGHT_PWM, drive.RIGHT_DIR) * VMAX
        th += (vr - vl) / TRACK_W * SLIP * DT
        x += (vl + vr) / 2 * math.cos(th) * DT
        y += (vl + vr) / 2 * math.sin(th) * DT
        path.append((x, y))
    dx, dy = objs[target][0] - x, objs[target][1] - y
    err = math.hypot(dx, dy)
    off = abs(math.sin(math.atan2(dy, dx) - th)) * err  # sideways offset from the arm's line
    # parked where the arm can reach: within 3 cm of the grasp distance, within 1.5 cm of dead ahead
    ok = brain.state == "DONE" and abs(err - arm.stop_distance(target)) < 0.03 and off < 0.015
    return ok, step * DT, err, brain.grip, path, objs


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("target", nargs="?", default="cube", choices=OBJECTS)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--trials", type=int, default=0)
    a = ap.parse_args()

    if a.trials:
        for t in OBJECTS:
            res = [run(t, s) for s in range(a.trials)]
            wins = [r for r in res if r[0]]
            avg = sum(r[1] for r in wins) / max(1, len(wins))
            print(f"{t:9s} {len(wins)}/{a.trials} reached, avg {avg:.1f} s")
    else:
        ok, secs, err, grip, path, objs = run(a.target, a.seed)
        print(f"{'reached' if ok else 'FAILED'} {a.target} in {secs:.1f} s, final error {err:.2f} m, grip {grip}")
        import matplotlib.pyplot as plt
        plt.plot(*zip(*path), "-", lw=1, label="robot path")
        for n, (ox, oy) in objs.items():
            plt.plot(ox, oy, "o" if n == a.target else "x", ms=10, label=n)
        plt.axis("equal"); plt.legend(); plt.title(f"seed {a.seed}: fetch {a.target}")
        os.makedirs(OUT, exist_ok=True); f = os.path.join(OUT, "sim.png")
        plt.savefig(f, dpi=120); print("saved", f)
