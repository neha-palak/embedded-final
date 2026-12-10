"""Manual control panel: drive the tracks, move the arm and claw, watch the camera with detections.

python3 scripts/gui.py                 # on the Jetson (needs a display); off the Jetson it drives fakes and prints
python3 scripts/gui.py --camera 0      # USB camera 0 instead of the Pi CSI camera
python3 scripts/gui.py --model best.pt # detect with a trained YOLO model

Drive: hold W/A/S/D or the arrow buttons (release = stop; a lost key release also stops it within 0.25 s), or set
each track with its slider (-100..100 %, stays until you move it back or press Zero; keys override while held).
Space = stop, Esc = emergency stop (STBY low, sliders to 0) until you press Enable.
Arm: nothing moves on start. Each slider drives only its own joint, live; next to it are the angle in arm.py's
convention and the pulse sent (us), so you can see which pulse gives which position. A joint's first move jumps it
from wherever it is to the slider value at full speed: keep hands clear and moves small. Limp = no pulse on any
servo. Default (servo down, claw closed), Release (open with servo up, then Default) and Pick <shape> (wrist up first)
use arm.py's real routines.
"""
import argparse, math, threading, time
import tkinter as tk

import cv2

import arm, drive, main, vision

HOLD_S = 0.25  # a key counts as held this long after its last press event (auto-repeat refreshes it)
KEYS = {"w": "fwd", "s": "back", "a": "left", "d": "right", "Up": "fwd", "Down": "back", "Left": "left", "Right": "right"}


class Panel:
    def __init__(self, root, camera, model=None):
        self.root, self.held, self.picking, self.pick_done = root, {}, False, None
        self.tracks = drive.Tracks(drive.GPIO or drive.FakeGPIO())
        self.claw = arm.Arm()  # no pulse until a joint is first moved (JetsonServos starts at 0 % duty)
        self.sent, self.pulse_lbl = set(), {}
        # raw pulse sliders, for calibrating SPAN / CAL: start at the default pose (arm.Arm.park: shoulder at REST,
        # roll at ROLL_DRIVE, claw closed)
        self.raw_default = {j: round(arm.pulse_us(j, d)) for j, d in
                            (("shoulder", math.degrees(arm.REST)), ("wrist_roll", math.degrees(arm.ROLL_DRIVE)),
                             ("claw", arm.DOF["claw"][2][1]))}
        self.raw_var = {j: tk.DoubleVar(value=self.raw_default[j]) for j in arm.CHANNEL}
        self.left_var, self.right_var = tk.DoubleVar(value=0), tk.DoubleVar(value=0)
        self.cam, self.det = vision.open_camera(camera), vision.make_detector(model)
        self.shoulder_var, self.claw_var = tk.DoubleVar(value=math.degrees(arm.REST)), tk.DoubleVar(value=0)
        self.roll_var = tk.DoubleVar(value=math.degrees(arm.ROLL_DRIVE))
        self.speed = tk.DoubleVar(value=0.5)
        self.build()
        for k in KEYS:
            root.bind(f"<KeyPress-{k}>", lambda e, k=k: self.held.__setitem__(KEYS[k], time.monotonic()))
        root.bind("<space>", lambda e: self.held.clear())
        root.bind("<Escape>", lambda e: self.estop())
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.drive_tick(); self.camera_tick()

    def build(self):
        r = self.root
        r.title("Pick-and-place: manual control")
        self.view = tk.Label(r, text="no camera", width=80, height=24)
        self.view.grid(row=0, column=0, rowspan=3, padx=6, pady=6)
        self.info = tk.Label(r, text="", justify="left", anchor="w", font=("Courier", 11))
        self.info.grid(row=3, column=0, sticky="w", padx=6)

        d = tk.LabelFrame(r, text="Drive (W A S D)")
        d.grid(row=0, column=1, padx=6, pady=6, sticky="n")
        for name, label, pos in (("fwd", "▲", (0, 1)), ("left", "◀", (1, 0)), ("back", "▼", (1, 1)), ("right", "▶", (1, 2))):
            b = tk.Button(d, text=label, width=4, height=2)
            b.grid(row=pos[0], column=pos[1])
            b.bind("<ButtonPress-1>", lambda e, n=name: self.held.__setitem__(n, math.inf))
            b.bind("<ButtonRelease-1>", lambda e, n=name: self.held.pop(n, None))
        tk.Scale(d, variable=self.speed, from_=0.1, to=1.0, resolution=0.05, orient="horizontal",
                 label="speed (fraction of MAX_DUTY)", length=200).grid(row=2, column=0, columnspan=3)
        tk.Button(d, text="■ STOP (Esc)", fg="#c0392b", command=self.estop).grid(row=3, column=0, columnspan=2, sticky="ew")
        tk.Button(d, text="Enable", command=self.tracks.enable).grid(row=3, column=2)
        for i, (side, var) in enumerate((("left", self.left_var), ("right", self.right_var))):
            tk.Scale(d, variable=var, from_=-100, to=100, resolution=5, orient="horizontal", length=200,
                     label=f"{side} track (% of MAX_DUTY {drive.MAX_DUTY}%)").grid(row=4 + i, column=0, columnspan=3)
        tk.Button(d, text="Zero tracks", command=self.zero_tracks).grid(row=6, column=0, columnspan=3, sticky="ew")
        self.track_lbl = tk.Label(d, text="", font=("Courier", 10), justify="left")
        self.track_lbl.grid(row=7, column=0, columnspan=3, sticky="w")

        a = tk.LabelFrame(r, text="Arm (each slider moves only its joint)")
        a.grid(row=0, column=2, padx=6, pady=6, sticky="n")
        for row, (joint, var, label) in enumerate((("shoulder", self.shoulder_var, "shoulder (deg, -90 up, 0 level, +ve down)"),
                                                   ("wrist_roll", self.roll_var, "wrist roll (deg, 0 = servo up, 185 = down)"),
                                                   ("claw", self.claw_var, "claw (deg closed, 0 = open)"))):
            lo, hi = arm.DOF[joint][2]
            tk.Scale(a, variable=var, from_=lo, to=hi, orient="horizontal", length=240, label=label,
                     command=lambda _, j=joint: self.move(j)).grid(row=row, column=0, columnspan=2)
            self.pulse_lbl[joint] = tk.Label(a, text="not sent", width=12, font=("Courier", 10))
            self.pulse_lbl[joint].grid(row=row, column=2)
        tk.Button(a, text="Default (claw closed)", command=self.park).grid(row=3, column=0, sticky="ew")
        tk.Button(a, text="Release (open, then Default)", command=self.release).grid(row=3, column=1, sticky="ew")
        tk.Button(a, text="Limp (no pulse)", command=self.limp).grid(row=3, column=2, sticky="ew")
        for i, shape in enumerate(arm.GRIPS):
            tk.Button(a, text=f"Pick {shape}", command=lambda s=shape: self.pick(s)).grid(row=4 + i // 3, column=i % 3)

        c = tk.LabelFrame(r, text="Raw pulse (us) 400-2600, bypasses arm.py's angles and limits: if a servo buzzes, back off")
        c.grid(row=1, column=2, rowspan=2, padx=6, pady=6, sticky="n")
        for row, joint in enumerate(arm.CHANNEL):
            # 400-2600: many servos turn a little past the nominal 500-2500 us (stop if one buzzes: it is at its end stop)
            tk.Scale(c, variable=self.raw_var[joint], from_=400, to=2600, resolution=10, orient="horizontal", length=240,
                     label=f"{joint} (pin {arm.PIN[arm.CHANNEL[joint]]})",
                     command=lambda _, j=joint: self.raw(j)).grid(row=row, column=0)
        tk.Button(c, text="Send defaults (" + ", ".join(f"{j} {v}" for j, v in self.raw_default.items()) + " us)",
                  command=self.raw_defaults).grid(row=3, column=0, sticky="ew")

    # --- drive: sent every 50 ms, so anything that stops the events stops the tracks
    def drive_tick(self):
        if self.pick_done:
            if self.pick_done == "release":  # arm.Arm.release ends in the default pose
                s, c, r = arm.REST, math.radians(arm.DOF["claw"][2][1]), arm.ROLL_DRIVE
            else:
                _, s, c = arm.plan(self.pick_done)[-1]
                r = arm.ROLL_HOLD
            self.shoulder_var.set(math.degrees(s)); self.claw_var.set(math.degrees(c))
            self.roll_var.set(math.degrees(r))
            self.pick_done, self.picking = None, False
            self.sent |= set(arm.CHANNEL)
            self.show_pulses()
        now = time.monotonic()
        on = {k for k, t in self.held.items() if now - t < HOLD_S}
        if on:  # keys / arrow buttons override the sliders while held
            fwd, turn = ("fwd" in on) - ("back" in on), ("right" in on) - ("left" in on)
            s = self.speed.get()
            left, right = max(-1, min(1, fwd + turn)) * s, max(-1, min(1, fwd - turn)) * s
        else:
            left, right = self.left_var.get() / 100, self.right_var.get() / 100
        self.tracks.set(left, right)
        self.track_lbl.config(text="\n".join(f"{n:5s} {v * 100:+4.0f}% -> pin duty {drive.to_pins(v)[1]:4.1f}% "
                                             f"{'fwd' if v > 0 else 'back' if v < 0 else 'stop'}"
                                             for n, v in (("left", left), ("right", right))))
        self.root.after(50, self.drive_tick)

    def zero_tracks(self):
        self.left_var.set(0); self.right_var.set(0)

    def estop(self):
        self.held.clear(); self.zero_tracks()
        self.tracks.stop(); self.tracks.estop()

    # --- arm
    def joint_deg(self, joint):
        return {"shoulder": self.shoulder_var, "wrist_roll": self.roll_var, "claw": self.claw_var}[joint].get()

    def move(self, joint):
        """Send one joint's slider value (the others keep whatever they last got, or no pulse)."""
        if not self.picking:
            self.claw.pwm.set_us(arm.CHANNEL[joint], arm.pulse_us(joint, self.joint_deg(joint)))
            self.sent.add(joint)
            self.show_pulses()

    def raw(self, joint):
        """Send the raw pulse slider straight to the servo (the angle slider's label shows 'raw')."""
        if not self.picking:
            self.claw.pwm.set_us(arm.CHANNEL[joint], self.raw_var[joint].get())
            self.sent.discard(joint)
            self.pulse_lbl[joint].config(text=f"{self.raw_var[joint].get():5.0f} raw")

    def raw_defaults(self):
        """Every joint to its default pulse at once (sliders follow): the pose for remounting the horns."""
        for joint, us in self.raw_default.items():
            self.raw_var[joint].set(us)
            self.raw(joint)

    def show_pulses(self):
        for joint, lbl in self.pulse_lbl.items():
            lbl.config(text=f"{arm.pulse_us(joint, self.joint_deg(joint)):5.0f} us" if joint in self.sent else "not sent")

    def limp(self):
        if not self.picking:
            for ch in arm.CHANNEL.values():
                self.claw.pwm.off(ch)
            self.sent.clear()
            self.show_pulses()

    def park(self):
        """Default pose: arm at REST, claw servo down, claw closed (arm.Arm.park)."""
        if not self.picking:
            self.shoulder_var.set(math.degrees(arm.REST)); self.claw_var.set(arm.DOF["claw"][2][1])
            self.roll_var.set(math.degrees(arm.ROLL_DRIVE))
            self.claw.park()
            self.sent |= set(arm.CHANNEL)
            self.show_pulses()

    def release(self):
        """arm.Arm.release in a thread (about 1 s): open the claw with the servo up, then back to the default pose."""
        self.background(self.claw.release, "release")

    def pick(self, shape):
        """arm.py's pick (about 7 s: wrist up first) in a thread; sliders are locked meanwhile, then follow the last pose."""
        self.background(lambda: self.claw.pick(shape), shape)

    def background(self, fn, done):
        if self.picking:
            return
        self.picking = True
        self.sent |= set(arm.CHANNEL)

        def go():
            try:
                fn()
            finally:
                self.pick_done = done  # the main thread syncs the sliders (Tk isn't thread-safe)
        threading.Thread(target=go, daemon=True).start()

    # --- camera
    def camera_tick(self):
        ok, frame = self.cam.read() if self.cam.isOpened() else (False, None)
        if ok:
            lines = []
            vision.draw(frame, self.det)  # every blob: shape guess, fill, height/width
            for name in self.det.shapes():
                hit = self.det.find(frame, name)
                if hit:
                    b, d, _ = hit
                    cb, cd = main.to_chassis(b, d)
                    lines.append(f"{name:9s} {math.degrees(cb):+5.1f} deg  {cd * 100:5.1f} cm from centre "
                                 f"(park at {arm.stop_distance(name) * 100:.1f})")
            self.info.config(text="\n".join(lines) or ("no calibrated object in view" if self.det.shapes() else "no calibration: vision.py calibrate floor, then <object>"))
            png = cv2.imencode(".png", frame)[1].tobytes()
            self.img = tk.PhotoImage(data=png)  # kept on self or Tk drops it
            self.view.config(image=self.img, text="", width=self.img.width(), height=self.img.height())
        else:
            self.view.config(image="", text="no camera frame: check the camera and --camera")
        self.root.after(60, self.camera_tick)

    def close(self):
        self.estop(); self.tracks.close(); self.cam.release()
        self.root.destroy()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", default="csi", help="csi (Pi camera, default) or a USB camera index")
    ap.add_argument("--model", help="trained YOLO weights (training/); without it, detect by shape")
    ap.add_argument("--smoke", action="store_true", help=argparse.SUPPRESS)  # open, run 1.5 s, close (for testing)
    a = ap.parse_args()
    root = tk.Tk()
    p = Panel(root, a.camera, a.model)
    if a.smoke:
        root.after(1500, p.close)
    root.mainloop()
