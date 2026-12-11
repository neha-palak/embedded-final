"""gui.py plus missions: start a search-and-pick from the panel and still use every slider while it runs.

python3 scripts/console.py --camera 0                       # shape detector (vision.py calibrate floor / <part>)
~/envs/robot/bin/python scripts/console.py --camera 0 --model parts.pt 

Mission box: choose the part, Start. The robot approaches (main.py's logic: robot.Brain), parks and picks.
"Spin to search" off (default): it stands still until the part is in front of the camera, no spinning.
Intervening, any time:
  - drag an arm slider (angle or raw pulse): that joint is yours until the next arm routine starts; the running pick
    goes on with the other joints. So if the claw is off, drag the shoulder or claw and the rest still happens.
  - hold W/A/S/D: drives the tracks over the mission's command while held.
  - Stop mission / Esc: tracks stop, mission ends, a running pick is cut where it is. Default parks the arm.
Pick <part> buttons pick in place (part already under the claw), with the same slider override.
"""
import argparse, json, math, os, threading, time
import tkinter as tk

import arm, drive, gui, gyro, main, robot, vision
from robot import Brain

CH_JOINT = {ch: j for j, ch in arm.CHANNEL.items()}
LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "simulations", "outputs", "console_log.csv")
TURN_K = 0.7     # x the steering part of APPROACH commands
MIN_MOVE = 0.42  # track command the base needs to move at all on the floor
TOUCH_S = 1.0  # a slider counts as the user's for this long after a press/drag on it (else it's the panel syncing it)
# Gyro steering in APPROACH (Dec 11): the camera says where the part is, the gyro (200 Hz, no lag) does the turning.
# Before, turns were steered on the picture alone: it lagged, the tracks pull right, and every turn overshot or hunted.
FRAME_LAG = 0.10  # s: age of a camera frame when its bearing is used (vision.Latest keeps this small)
GYRO_KT = 0.02    # turn command per degree of heading error while driving
TURN_MAX = 0.25
SPIN_CMD = 0.42   # turning on the spot: the weakest command that moves the tracks (~18 deg/s)
SPIN_START, SPIN_STOP = 1.5, 1.0  # deg: start a spot turn beyond this error; cut the power inside this (it coasts ~1 deg)
# Check after a pick + retry (Dec 11). The servos give no feedback, so "did the claw close on nothing" is answered by
# the camera: back up, lower the closed claw to the driving pose and look. Part still on the floor = missed.
SQUARE_MAX_S = 2.5    # after the creep: turn on the spot back to the aimed heading before picking, give up after this
SQUARE_STILL_S = 0.4  # on heading and not turning for this long (covers the coast) -> pick
RETREAT_S = 1.3       # s backing up at BLIND_CMD (~25 cm; 0.9 s left the duck only partly in view, Dec 11)
LOOK_FRAMES = 10      # frames looked at after backing up; the part in LOOK_HITS of them = it is still on the floor
LOOK_HITS = 3
PART_EXTRA = {"sensor": 0.005}  # m on top of the creep extra slider, per part (-0.015 stopped short with the gyro on, Dec 11)
RETRIES = 3           # extra attempts per Start
REACH_EXTRA = 0.05   # m added to the blind creep (robot.BLIND_EXTRA; 0.02, then 0.035, stopped at the duck's near side, Dec 11); live slider


class Aborted(Exception):
    pass


class Guard:
    """Between arm.Arm and the servos. hand() = the user's slider: sent, and the joint is claimed.
    set_us() = an arm routine: dropped for claimed joints; after abort, the routine's thread gets Aborted instead."""
    def __init__(self, pwm):
        self.pwm, self.manual, self.abort, self.us = pwm, set(), False, {}

    def set_us(self, ch, us):
        if self.abort and threading.current_thread() is not threading.main_thread():
            raise Aborted
        if ch not in self.manual:
            self.pwm.set_us(ch, us)
            self.us[ch] = us

    def hand(self, ch, us):
        self.manual.add(ch)
        self.pwm.set_us(ch, us)
        self.us[ch] = us

    def off(self, ch):
        self.pwm.off(ch)
        self.us.pop(ch, None)


def deg_from_us(joint, us):
    """Inverse of arm.pulse_us (inside the joint's range)."""
    off, sign = arm.CAL[joint]
    servo = (us - arm.PULSE_US[0]) / (arm.PULSE_US[1] - arm.PULSE_US[0]) * arm.SPAN[joint]
    return (servo - off) / sign


class Console(gui.Panel):
    def __init__(self, root, camera, model=None):
        blind_file = main.CREEP_FILE
        self.blind = json.load(open(blind_file))["speed"] if os.path.exists(blind_file) else None
        self.brain, self.mission, self.auto = Brain(self.blind), False, (0.0, 0.0)
        try:
            self.gyro = gyro.Gyro()  # keeps the blind creep straight
        except Exception as e:
            self.gyro = None
            print("no gyro, blind creep uses the fixed balance only:", e)
        self.busy, self.arm_result, self.touch, self.out = None, None, {}, (0.0, 0.0)
        self.goal, self.steer, self.spinning, self.square = None, None, 0, None  # gyro heading of the part; (forward cmd, spot turn?)
        self.check, self.tries, self.picked = None, 0, None  # after-pick check: [phase, ...]; retries used; part name
        self.target = tk.StringVar(value=next(iter(arm.GRIPS)))
        self.spin = tk.BooleanVar(value=True)
        self.boost = tk.DoubleVar(value=1.8)
        self.trim = tk.DoubleVar(value=main.CAM_Y * 100)
        super().__init__(root, camera, model)
        self.claw.pwm = Guard(self.claw.pwm)
        root.title("Pick-and-place: console")

    def build(self):
        super().build()
        m = tk.LabelFrame(self.root, text="Mission")
        m.grid(row=1, column=1, rowspan=2, padx=6, pady=6, sticky="n")
        tk.OptionMenu(m, self.target, *arm.GRIPS).grid(row=0, column=0, sticky="ew")
        tk.Checkbutton(m, text="spin to search", variable=self.spin).grid(row=0, column=1)
        tk.Button(m, text="▶ Start", bg="#27ae60", fg="white", command=self.start).grid(row=1, column=0, sticky="ew")
        tk.Button(m, text="■ Stop mission", fg="#c0392b", command=self.stop_mission).grid(row=1, column=1, sticky="ew")
        self.state_lbl = tk.Label(m, text="IDLE", font=("Courier", 14, "bold"), width=22, anchor="w")
        self.state_lbl.grid(row=2, column=0, columnspan=2, sticky="w")
        self.arm_lbl = tk.Label(m, text="", font=("Courier", 10), anchor="w", justify="left")
        self.arm_lbl.grid(row=3, column=0, columnspan=2, sticky="w")
        tk.Scale(m, variable=self.boost, from_=1.0, to=3.0, resolution=0.1, orient="horizontal", length=200,
                 label="mission speed (x approach command)").grid(row=5, column=0, columnspan=2)
        tk.Scale(m, variable=self.trim, from_=-12, to=12, resolution=0.5, orient="horizontal", length=200,
                 label="aim trim (cm, + = claw lands more left)",
                 command=lambda _: setattr(main, "CAM_Y", self.trim.get() / 100)).grid(row=6, column=0, columnspan=2)
        self.bal = tk.DoubleVar(value=robot.BLIND_TRIM * 100)
        tk.Scale(m, variable=self.bal, from_=-20, to=20, resolution=1, orient="horizontal", length=200,
                 label="creep balance (%, + = curves more left; gyro adds hold)",
                 command=lambda _: setattr(robot, "BLIND_TRIM", self.bal.get() / 100)).grid(row=7, column=0, columnspan=2)
        robot.BLIND_EXTRA = REACH_EXTRA  # real robot only: the sims keep robot.py's own value
        self.extra = tk.DoubleVar(value=REACH_EXTRA * 100)
        tk.Scale(m, variable=self.extra, from_=-3, to=8, resolution=0.5, orient="horizontal", length=200,
                 label="creep extra (cm, + = claw lands further ahead)",
                 command=lambda _: setattr(robot, "BLIND_EXTRA", self.extra.get() / 100)).grid(row=8, column=0, columnspan=2)
        tk.Label(m, text=f"blind finish: {'on, %.3f m/s' % self.blind if self.blind else 'off (creep.py not run)'}",
                 font=("Courier", 9)).grid(row=9, column=0, columnspan=2, sticky="w")
        # find every slider's joint, so a press/drag on it marks the user's touch
        names = {str(v): j for j, v in (("shoulder", self.shoulder_var), ("wrist_roll", self.roll_var), ("claw", self.claw_var))}
        names.update({str(v): j for j, v in self.raw_var.items()})
        stack = [self.root]
        while stack:
            w = stack.pop()
            stack += w.winfo_children()
            if isinstance(w, tk.Scale) and str(w.cget("variable")) in names:
                j = names[str(w.cget("variable"))]
                for ev in ("<ButtonPress-1>", "<B1-Motion>"):
                    w.bind(ev, lambda e, j=j: self.touch.__setitem__(j, time.monotonic()), add="+")

    # --- mission
    def start(self, retry=False):
        if self.busy:
            return
        self.brain = Brain(self.blind)
        self.brain.hear("robot"); self.brain.hear(self.picked if retry else self.target.get())
        self.check = None
        if not retry:
            self.tries = 0
        os.makedirs(os.path.dirname(LOG), exist_ok=True)
        if not retry and os.path.exists(LOG):  # keep every run: the old log moves to console_log_<its time>.csv
            os.replace(LOG, LOG[:-4] + time.strftime("_%m%d_%H%M%S", time.localtime(os.path.getmtime(LOG))) + ".csv")
        self.log = open(LOG, "a" if retry else "w")  # one line per mission step, for checking a run afterwards
        self.log.write(f"t,state,seen,cam_deg,cam_cm,chassis_deg,chassis_cm,filt_cm,left,right,boost,trim_cm,gyro_deg,out_left,out_right,goal_deg,gyro_bias\n")
        self.t0 = time.monotonic()
        self.mission, self.auto, self.goal, self.steer = True, (0.0, 0.0), None, None
        self.square = None
        self.tracks.enable()
        self.park()  # driving pose: servo down, camera clear

    def stop_mission(self):
        self.mission, self.auto, self.check, self.square = False, (0.0, 0.0), None, None
        self.brain = Brain(self.blind)
        self.tracks.stop()
        if self.busy:
            self.claw.pwm.abort = True

    def estop(self):
        self.stop_mission()
        super().estop()

    def step(self, hit):
        b = self.brain
        move = b.step(main.to_chassis(*hit[:2]) if hit else None)
        if b.state == "SEARCH":  # turn on the spot until the part is seen: robot.Brain's spin is below MIN_MOVE on the real
            move = (-SPIN_CMD, SPIN_CMD) if self.spin.get() else (0.0, 0.0)  # tracks, and it also creeps forward blind
        self.steer = None
        if b.state == "APPROACH" and self.gyro:
            k = self.boost.get()
            if b.filt and b.filt[1] < b.stop_at() + 0.08:
                k = min(k, 1.3)  # gentle near the stop
            if hit:  # where the part is, as a gyro heading: the robot's heading when the frame was taken + its bearing
                self.goal = self.gyro.ago(FRAME_LAG) + math.degrees(main.to_chassis(*hit[:2])[0])
            spot = abs(move[0] + move[1]) < 1e-6 and move[0] != move[1]  # the Brain wants a turn on the spot
            if self.goal is not None:
                self.steer = ((move[0] + move[1]) / 2 * k, spot)  # drive_tick (20 Hz) does the steering
        elif b.state == "APPROACH":  # no gyro: steer on the picture; sim-tuned commands are too weak for the real tracks
            k = self.boost.get()
            if b.filt and b.filt[1] < b.stop_at() + 0.08:
                k = min(k, 1.3)  # gentle near the stop: the camera lags, full boost overshoots and hunts back and forth
            # boost the forward part only: steering is already strong, since the camera rides 23 cm ahead of the
            # turning centre (a small turn swings the part across the picture; full boost overshot it out of view)
            fwd, turn = (move[0] + move[1]) / 2 * k, (move[1] - move[0]) / 2 * TURN_K
            move = tuple(max(-1.0, min(1.0, v)) for v in (fwd - turn, fwd + turn))
            m = max(abs(v) for v in move)
            if 0 < m < MIN_MOVE:  # below this the tracks stall (log, Dec 11: 0.27 didn't move); keep the steering ratio
                move = tuple(v * MIN_MOVE / m for v in move)
        self.auto = move
        if getattr(self, "log", None):
            ch = main.to_chassis(*hit[:2]) if hit else None
            self.log.write(f"{time.monotonic() - self.t0:.2f},{b.state},{int(bool(hit))},"
                           f"{math.degrees(hit[0]) if hit else '':.6},{hit[1] * 100 if hit else '':.5},"
                           f"{math.degrees(ch[0]) if ch else '':.6},{ch[1] * 100 if ch else '':.5},"
                           f"{b.filt[1] * 100 if b.filt else '':.5},{move[0]:.2f},{move[1]:.2f},"
                           f"{self.boost.get():.1f},{main.CAM_Y * 100:.1f},"
                           f"{self.gyro.heading if self.gyro else float('nan'):.1f},{self.out[0]:.2f},{self.out[1]:.2f},"
                           f"{self.goal if self.goal is not None else float('nan'):.1f},{self.gyro.bias if self.gyro else float('nan'):.2f}\n")
            self.log.flush()
        if b.state == "BLIND" and b.until is None:  # lift the claw over the part; the blind clock starts next step
            self.auto = (0.0, 0.0)
            self.tracks.stop()
            self.run_arm(self.claw.clear, "lift claw")
            robot.BLIND_EXTRA = self.extra.get() / 100 + PART_EXTRA.get(b.target, 0)  # read on the next step
            if self.gyro:
                self.gyro.reset(math.degrees(b.aim))  # standing still: creep toward the part's settled bearing
        elif b.state == "DONE":
            self.auto, self.mission = (0.0, 0.0), False
            self.tracks.stop()
            self.picked = b.target
            if self.gyro and b.until is not None:  # crept: the claw is off by the heading error, turn it out first
                now = time.monotonic()
                self.goal, self.spinning = self.gyro.target, 0
                self.square = [now + SQUARE_MAX_S, now, self.gyro.heading - self.gyro.target]  # deadline, on since, error
            else:
                self.pick_now()

    def square_step(self):
        """After the creep (drive_tick turns the robot): once it's back on the aimed heading and still, pick."""
        now, err = time.monotonic(), self.gyro.heading - self.gyro.target
        if self.spinning or abs(err) > SPIN_START:
            self.square[1] = now
        if now - self.square[1] < SQUARE_STILL_S and now < self.square[0]:
            return
        if getattr(self, "log", None):
            self.log.write(f"# squared up before pick: creep ended {self.square[2]:+.1f} deg off, now {err:+.1f} (+ = left)\n")
            self.log.flush()
        self.square = None
        self.tracks.stop()
        self.pick_now()

    def pick_now(self):
        t, start = self.picked, arm.CLEAR if self.blind else arm.REST
        print(f"picking {t} at {self.brain.dist * 100:.1f} cm")
        self.run_arm(lambda: self.claw.pick(t, start), f"mission pick {t}")

    # --- arm routines in a thread; sliders stay live
    def run_arm(self, fn, name):
        if self.busy:
            return
        g = self.claw.pwm
        g.manual.clear(); g.abort = False
        self.busy, self.sent = name, self.sent | set(arm.CHANNEL)

        def go():
            try:
                fn(); res = "done"
            except Aborted:
                res = "stopped"
            except Exception as e:  # shown in the panel, the GUI keeps running
                res = f"error: {e}"
            self.arm_result = (name, res)  # the Tk thread picks it up
        threading.Thread(target=go, daemon=True).start()

    def background(self, fn, done):  # gui.Panel's Pick <part> / Release buttons
        if done == "release":  # open the claw, back 15 cm (drive_tick), then the default pose
            self.tracks.enable()
            self.run_arm(self.claw.drop, "release")
        else:
            self.run_arm(fn, f"pick {done}")

    def touched(self, joint):
        return time.monotonic() - self.touch.get(joint, 0) < TOUCH_S

    def move(self, joint):
        if self.busy and not self.touched(joint):
            return  # the panel following the routine, not the user
        self.claw.pwm.hand(arm.CHANNEL[joint], arm.pulse_us(joint, self.joint_deg(joint)))
        self.sent.add(joint)
        self.show_pulses()

    def raw(self, joint):
        if self.busy and not self.touched(joint):
            return
        self.claw.pwm.hand(arm.CHANNEL[joint], self.raw_var[joint].get())
        self.sent.discard(joint)
        self.pulse_lbl[joint].config(text=f"{self.raw_var[joint].get():5.0f} raw")

    def limp(self):
        if self.busy:
            self.claw.pwm.abort = True
        g = self.claw.pwm
        g.manual.clear()
        for ch in arm.CHANNEL.values():
            g.off(ch)
        self.sent.clear()
        self.show_pulses()

    def park(self):
        if self.busy:
            self.claw.pwm.abort = True
        self.claw.pwm.manual.clear()
        self.picking = False
        super().park()

    def sync_sliders(self, every=False):
        """Sliders follow what the servos were last sent (the user's own joints only when every=True)."""
        g = self.claw.pwm
        for ch, us in list(g.us.items()):
            j = CH_JOINT[ch]
            if every or ch not in g.manual:
                {"shoulder": self.shoulder_var, "wrist_roll": self.roll_var, "claw": self.claw_var}[j].set(round(deg_from_us(j, us), 1))
                self.raw_var[j].set(round(us))

    def check_step(self, frame, blobs):
        """After a mission pick: back up, lower the closed claw to the driving pose, look for the part on the floor."""
        c, t = self.check, self.picked
        if c[0] == "release":  # backed away from the dropped part: now the default pose (closes the claw)
            if time.monotonic() >= c[1]:
                self.check = None
                self.tracks.stop()
                self.park()
                self.arm_lbl.config(text="released")
            return
        if c[0] == "back":
            if time.monotonic() >= c[1]:
                self.check = ["lower"]
                self.tracks.stop()
                closed = math.radians(arm.GRIPS[t]["close"])
                lift = arm.poses(t)["lift"]
                self.run_arm(lambda: self.claw.run([(0, lift, closed), (0.8, arm.REST, closed), (1.2, arm.REST, closed)]),
                             "lower to look")
        elif c[0] == "lower":
            if not self.busy:
                self.check = ["look", 0, 0]
        elif c[0] == "look":
            c[1] += 1
            # any sighting counts, also cut off by the picture's edge: ask the model itself, since blobs() drops those boxes
            # (Dec 11: duck at 0.91 in the corner of the picture, read as "holding" in 0/10 frames)
            seen = ([d[0] for d in self.det.model(frame) if d[1] >= vision.MIN_CONF.get(t, 0)] if hasattr(self.det, "model")
                    else [b[1] for b in blobs])
            c[2] += t in seen
            if c[1] >= LOOK_FRAMES:
                vision.cv2.imwrite(os.path.join(os.path.dirname(LOG), "check_last.jpg"), frame)  # what the check saw
                missed, self.check = c[2] >= LOOK_HITS, None
                if getattr(self, "log", None):
                    self.log.write(f"# check after pick: {t} seen on the floor in {c[2]}/{c[1]} frames -> "
                                   f"{'MISSED' if missed else 'holding it'} (retries used {self.tries})\n")
                    self.log.flush()
                if not missed:
                    self.arm_lbl.config(text=f"holding {t} (not on the floor any more)")
                elif self.tries < RETRIES:
                    self.tries += 1
                    self.arm_lbl.config(text=f"missed {t}: retry {self.tries} of {RETRIES}")
                    self.start(retry=True)
                else:
                    self.arm_lbl.config(text=f"missed {t} {RETRIES + 1} times: gave up")

    def gyro_steer(self, fwd, spot):
        """Track commands that point the robot at self.goal (the part's gyro heading) while driving fwd."""
        err = self.goal - self.gyro.heading  # deg, + = the part is to the left
        if spot:  # on the spot: fixed power until nearly there, then let it coast in (no hunting on a late picture)
            if abs(err) > SPIN_START or (self.spinning and abs(err) > SPIN_STOP and self.spinning * err > 0):
                self.spinning = 1 if err > 0 else -1
                return -SPIN_CMD * self.spinning, SPIN_CMD * self.spinning
            self.spinning = 0
            return 0.0, 0.0
        self.spinning = 0
        if not fwd:
            return 0.0, 0.0
        turn = max(-TURN_MAX, min(TURN_MAX, GYRO_KT * err)) + robot.BLIND_TRIM * fwd  # + the tracks' pull to the right
        cmd = [max(-1.0, min(1.0, v)) for v in (fwd - turn, fwd + turn)]
        m = max(abs(v) for v in cmd)
        if 0 < m < MIN_MOVE:  # below this the tracks stall
            cmd = [v * MIN_MOVE / m for v in cmd]
        return cmd[0], cmd[1]

    # --- 20 Hz: tracks
    def drive_tick(self):
        now = time.monotonic()
        on = {k for k, t in self.held.items() if now - t < gui.HOLD_S}
        if on:  # keys / arrow buttons override everything while held
            fwd, turn = ("fwd" in on) - ("back" in on), ("right" in on) - ("left" in on)
            s = self.speed.get()
            left, right = max(-1, min(1, fwd + turn)) * s, max(-1, min(1, fwd - turn)) * s
        elif self.check and self.check[0] in ("back", "release"):  # straight back from the pick, part (if held) still in the claw
            t = self.gyro.trim(-robot.BLIND_TRIM) if self.gyro else -robot.BLIND_TRIM  # in reverse the pull is to the left
            left, right = -robot.BLIND_CMD * (1 + t), -robot.BLIND_CMD * (1 - t)
        elif self.square:
            left, right = self.gyro_steer(0.0, True)
        elif self.mission:
            left, right = (0.0, 0.0) if self.busy else self.auto
            if self.steer and not self.busy and self.brain.state == "APPROACH":
                left, right = self.gyro_steer(*self.steer)
            if self.brain.state == "BLIND" and (left or right):  # tracks aren't matched: creep curved right (Dec 11)
                t = self.gyro.trim(robot.BLIND_TRIM) if self.gyro else robot.BLIND_TRIM
                left, right = left * (1 - t), right * (1 + t)
        else:
            left, right = self.left_var.get() / 100, self.right_var.get() / 100
        self.tracks.set(left, right)
        self.out = (left, right)  # what the tracks really got (logged)
        if self.gyro:
            self.gyro.park(left == 0 and right == 0)
        self.track_lbl.config(text="\n".join(f"{n:5s} {v * 100:+4.0f}% -> pin duty {drive.to_pins(v)[1]:4.1f}% "
                                             f"{'fwd' if v > 0 else 'back' if v < 0 else 'stop'}"
                                             for n, v in (("left", left), ("right", right))))
        self.root.after(50, self.drive_tick)

    # --- camera + mission step
    def camera_tick(self):
        if self.arm_result:
            name, res = self.arm_result
            self.arm_result, self.busy = None, None
            self.sync_sliders(every=True)
            self.show_pulses()
            self.arm_lbl.config(text=f"{name}: {res}")
            if "pick" in name and not self.mission:
                self.brain = Brain(self.blind)
            if name == "release" and res == "done":
                if self.gyro:
                    self.gyro.reset()
                self.check = ["release", time.monotonic() + main.RELEASE_BACK / (self.blind or 0.19)]
            if name.startswith("mission pick") and res == "done":  # did it get the part? back up and look
                if self.gyro:
                    self.gyro.reset()
                self.check = ["back", time.monotonic() + RETREAT_S]
        elif self.busy:
            self.sync_sliders()
            mine = ", ".join(CH_JOINT[c] for c in self.claw.pwm.manual)
            self.arm_lbl.config(text=f"{self.busy}..." + (f"\nyours: {mine}" if mine else ""))

        ok, frame = self.cam.read() if self.cam.isOpened() else (False, None)
        if not ok:
            self.view.config(image="", text="no camera frame: check the camera and --camera")
            self.root.after(50, self.camera_tick)
            return
        blobs = self.det.blobs(frame)  # one detector run per frame
        hit = self.det.find(frame, self.brain.target, blobs) if self.brain.target else None
        if self.mission and not self.busy:
            self.step(hit)
        elif self.square:
            self.square_step()
        elif self.check:
            self.check_step(frame, blobs)
        b = self.brain
        self.state_lbl.config(text="RELEASE (backing off)" if self.check and self.check[0] == "release" else
                              f"CHECK {self.picked} ({self.check[0]})" if self.check else
                              f"{b.state} {b.target or ''}" if (self.mission or self.busy) else "IDLE")

        vision.draw(frame, self.det, blobs)
        H, W = frame.shape[:2]
        lines = []
        for box, label, _, _ in blobs:
            where = self.det.locate(label, box, W, H) if label and self.det.ready(label) else None
            if where:
                cb, cd = main.to_chassis(*where)
                lines.append(f"{label:9s} {math.degrees(cb):+5.1f} deg  {cd * 100:5.1f} cm from centre "
                             f"(park at {arm.stop_distance(label) * 100:.1f})" if label in arm.GRIPS else
                             f"{label:9s} {math.degrees(cb):+5.1f} deg  {cd * 100:5.1f} cm")
        cv2 = vision.cv2
        line = f"{b.state} {b.target or ''}" if self.mission else "IDLE"
        if hit:
            x, y, w, h = hit[2]
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 255), 3)
            cb, cd = main.to_chassis(*hit[:2])
            line += f"  {cd * 100:.0f} cm, {math.degrees(cb):+.0f} deg"
        cv2.putText(frame, line, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
        cv2.putText(frame, line, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        self.info.config(text="\n".join(lines) or "nothing with a known distance in view")
        self.img = tk.PhotoImage(data=cv2.imencode(".png", frame)[1].tobytes())
        self.view.config(image=self.img, text="", width=self.img.width(), height=self.img.height())
        self.root.after(30, self.camera_tick)

    def close(self):
        self.stop_mission()
        if self.gyro:
            self.gyro.close()
        super().close()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", default="csi", help="csi (Pi camera) or a USB camera index (0)")
    ap.add_argument("--model", help="trained YOLO weights; without it, detect by shape")
    ap.add_argument("--cam-x", type=float, help="cm from the chassis centre forward to the lens (default 23.5)")
    ap.add_argument("--smoke", action="store_true", help=argparse.SUPPRESS)
    a = ap.parse_args()
    if a.cam_x is not None:
        main.CAM_X = a.cam_x / 100
    root = tk.Tk()
    c = Console(root, a.camera, a.model)
    if a.smoke:
        root.after(2500, c.close)
    root.mainloop()
