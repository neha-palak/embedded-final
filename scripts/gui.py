"""Manual control panel: drive the tracks, move the arm and claw, watch the camera with detections.

python3 scripts/gui.py                 # on the Jetson (needs a display); off the Jetson it drives fakes and prints
python3 scripts/gui.py --camera 0      # USB camera 0 instead of the Pi CSI camera
python3 scripts/gui.py --model best.pt # detect with a trained YOLO model

Drive: hold W/A/S/D or the arrow buttons (release = stop; a lost key release also stops it within 0.25 s).
Space = stop, Esc = emergency stop (STBY low) until you press Enable. Arm: sliders send the angle live
(keep moves small: servos jump to the target at full speed); Stow / Pick <shape> use arm.py's real routines.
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
        self.claw = arm.Arm()
        self.claw.stow()
        self.cam, self.det = vision.open_camera(camera), vision.make_detector(model)
        self.shoulder_var, self.claw_var = tk.DoubleVar(value=math.degrees(arm.REST)), tk.DoubleVar(value=0)
        self.roll_var = tk.DoubleVar(value=math.degrees(arm.ROLL_HOLD))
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

        a = tk.LabelFrame(r, text="Arm")
        a.grid(row=1, column=1, padx=6, pady=6, sticky="n")
        lo, hi = arm.DOF["shoulder"][2]
        tk.Scale(a, variable=self.shoulder_var, from_=lo, to=hi, orient="horizontal", length=240, label="shoulder (deg, +ve = down)",
                 command=lambda _: self.move()).grid(row=0, column=0, columnspan=3)
        lo, hi = arm.DOF["wrist_roll"][2]
        tk.Scale(a, variable=self.roll_var, from_=lo, to=hi, orient="horizontal", length=240, label="wrist roll (deg)",
                 command=lambda _: self.move()).grid(row=1, column=0, columnspan=3)
        lo, hi = arm.DOF["claw"][2]
        tk.Scale(a, variable=self.claw_var, from_=lo, to=hi, orient="horizontal", length=240, label="claw (deg closed)",
                 command=lambda _: self.move()).grid(row=2, column=0, columnspan=3)
        tk.Button(a, text="Stow / open claw", command=self.stow).grid(row=3, column=0, columnspan=3, sticky="ew")
        for i, shape in enumerate(arm.GRIPS):
            tk.Button(a, text=f"Pick {shape}", command=lambda s=shape: self.pick(s)).grid(row=4 + i // 3, column=i % 3)

    # --- drive: sent every 50 ms, so anything that stops the events stops the tracks
    def drive_tick(self):
        if self.pick_done:
            _, s, c = arm.plan(self.pick_done)[-1]
            self.shoulder_var.set(math.degrees(s)); self.claw_var.set(math.degrees(c))
            self.roll_var.set(math.degrees(arm.ROLL_HOLD))
            self.pick_done, self.picking = None, False
        now = time.monotonic()
        on = {k for k, t in self.held.items() if now - t < HOLD_S}
        fwd, turn = ("fwd" in on) - ("back" in on), ("right" in on) - ("left" in on)
        s = self.speed.get()
        self.tracks.set(max(-1, min(1, fwd + turn)) * s, max(-1, min(1, fwd - turn)) * s)
        self.root.after(50, self.drive_tick)

    def estop(self):
        self.held.clear()
        self.tracks.stop(); self.tracks.estop()

    # --- arm
    def move(self):
        if not self.picking:
            self.claw.set(math.radians(self.shoulder_var.get()), math.radians(self.claw_var.get()),
                          math.radians(self.roll_var.get()))

    def stow(self):
        if not self.picking:
            self.shoulder_var.set(math.degrees(arm.REST)); self.claw_var.set(0)
            self.roll_var.set(math.degrees(arm.ROLL_HOLD))
            self.claw.stow()

    def pick(self, shape):
        """Run arm.py's pick (6 s) in a thread; sliders are locked meanwhile and then follow the last pose."""
        if self.picking:
            return
        self.picking = True

        def go():
            try:
                self.claw.pick(shape)
            finally:
                self.pick_done = shape  # the main thread syncs the sliders (Tk isn't thread-safe)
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
