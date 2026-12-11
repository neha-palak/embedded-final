"""Camera detector: finds the named object by SHAPE on a plain floor, returns (bearing, distance) for robot.py.

python3 scripts/vision.py calibrate floor   # camera sees only bare floor; press SPACE (learns what "floor" looks like)
python3 scripts/vision.py calibrate ball    # ball 30 cm in front of the camera, centred; press SPACE (then cube, cylinder)
python3 scripts/vision.py                   # live view: every blob on the floor, what shape it looks like, and its numbers
default camera: the Raspberry Pi CSI camera on the Jetson; `--camera 0` for a USB camera instead
python3 scripts/vision.py calibrate ground  # once per camera position: click floor points at known distances; with
                                            # --model, distance then comes from where the part meets the floor
add `--model best.pt` to use a trained YOLO model instead (training/): any colour, any floor; calibrate
`calibrate <name>` per object (30 cm) as before, but no floor calibration is needed

Objects can be any colour. Anything that doesn't look like the floor is an object; its silhouette says which:
  ball      round (fills ~79% of its bounding box), about as tall as wide
  cube      square (fills ~100%), about as tall as wide
  cylinder  upright rectangle (fills ~100%), clearly taller than wide
Distance comes from the object's HEIGHT in the image (k learned at 30 cm). Needs a plain floor with no object
the same colour as the floor, objects fully in view (blobs touching the image edge are skipped), and the
camera tilted down so the top of the frame (HORIZON) is ignored. Thresholds below are tunable: the live
view prints each blob's fill and height/width so you can see why one is called a ball or a cube.
"""
import json, math, os, sys, time

import cv2
import numpy as np

CAL_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "vision_cal.json")
HFOV = math.radians(62)  # camera's horizontal field of view (datasheet); only used for the bearing
CAL_DIST = 0.30          # m: where the object sits during calibration
MIN_AREA = 400           # px: smaller blobs are noise
HORIZON = 0.25           # top fraction of the frame ignored (walls, background)
MIN_TOL = 12             # floor colour tolerance never below this (Lab units)
RECT_FILL = 0.89         # fill (area / bounding box) above this = rectangle, below = round
TALL = 1.3               # height / width above this = cylinder; between SQUARE and TALL = cube/ball
SQUARE = (0.7, 1.3)      # height / width range of a ball or cube


def open_camera(src="csi"):
    if src == "csi":  # Jetson CSI camera through GStreamer
        # IMX219 (Pi camera v2) mode 3 = 1640x1232, the whole sensor binned 2x2: the full 62 deg HFOV. The 1280x720
        # request this used before ran mode 2 (1920x1080), a centre crop of only ~39 deg, so bearings came out ~1.6x
        # too big. Scaled to 640x480 like the USB camera. flip-method=2 turns it 180 deg: the camera is mounted
        # upside down on the robot (Dec 9); without it YOLO sees inverted parts and bearings come out mirrored.
        pipe = ("nvarguscamerasrc sensor-mode=3 ! video/x-raw(memory:NVMM),width=1640,height=1232,framerate=30/1 ! "
                "nvvidconv flip-method=2 ! video/x-raw,format=BGRx,width=640,height=480 ! videoconvert ! "
                "video/x-raw,format=BGR ! appsink drop=1")
        # Argus sets up its frame stream through EGL on $DISPLAY when it is set, and on this Jetson's X desktop that
        # fails ("Failed to create FrameConsumer", Dec 9). Without DISPLAY it uses the GPU directly and works, so hide
        # it while the camera opens and put it back for the cv2.imshow window.
        display = os.environ.pop("DISPLAY", None)
        try:
            cam = cv2.VideoCapture(pipe, cv2.CAP_GSTREAMER)
            cam.read()  # the stream (and its EGL setup) starts on the first read
        finally:
            if display is not None:
                os.environ["DISPLAY"] = display
        return cam
    cam = cv2.VideoCapture(int(src))
    cam.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    return Latest(cam)


class Latest:
    """USB camera that always hands out its newest frame. OpenCV queues frames, and a loop slower than the camera's
    30 fps (detector + drawing: ~9 Hz) then reads old ones: the console log of Dec 11 showed the picture ~0.4 s behind
    the gyro, so every turn overshot. A thread keeps reading; read() waits for a frame it hasn't returned yet."""

    def __init__(self, cam):
        import threading
        self.cam, self.frame, self.n, self.seen, self.alive = cam, None, 0, 0, cam.isOpened()
        self.new = threading.Condition()
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self.alive:
            ok, frame = self.cam.read()
            if not ok:
                time.sleep(0.01)
                continue
            with self.new:
                self.frame, self.n = frame, self.n + 1
                self.new.notify_all()

    def read(self):
        with self.new:
            if self.new.wait_for(lambda: self.n != self.seen, timeout=1.0):
                self.seen = self.n
                return True, self.frame
        return False, None

    def isOpened(self):
        return self.cam.isOpened()

    def release(self):
        self.alive = False
        time.sleep(0.05)
        self.cam.release()

    def __getattr__(self, name):  # get / set and the rest go straight to the camera
        return getattr(self.cam, name)


def _lab_distance(frame, lab):
    """How far each pixel is from the floor colour (Lab, brightness counted half so shadows don't read as objects)."""
    px = cv2.cvtColor(cv2.GaussianBlur(frame, (7, 7), 0), cv2.COLOR_BGR2LAB).astype(np.float32) - np.array(lab, np.float32)
    px[..., 0] *= 0.5
    return np.sqrt((px ** 2).sum(axis=2))


def learn_floor(frame):
    """Floor model from a frame of bare floor: its median Lab colour and a tolerance from how much it varies."""
    lab = np.median(cv2.cvtColor(cv2.GaussianBlur(frame, (7, 7), 0), cv2.COLOR_BGR2LAB).reshape(-1, 3), axis=0)
    below = _lab_distance(frame, lab)[int(frame.shape[0] * HORIZON):]
    return {"lab": [float(v) for v in lab], "tol": max(MIN_TOL, float(np.percentile(below, 99)) * 1.5)}


# YOLO class name (as trained, see training/) -> the name the robot uses. Everything else the model sees is ignored.
# "DC-Motor": "motor" is off (Dec 9): the motor class was learned from 26 photos of a different motor and fires on the
# HC-SR04. Put it back once the model is retrained with photos of the real TT motor from the robot camera.
# The demo objects (objects.txt, Dec 9). Only names with a grip in arm.GRIPS can be targets (sensor, lcd, matrix; later
# motor and joystick); the rest are recognise-only, labelled on screen like the jumper wires. Target names are one word:
# typed and spoken commands are split on spaces. Joystick isn't a class yet: it needs
# robot-camera photos and a retrain, like the motor.
RUNTIME = {"Ultrasonic_Sensor": "sensor", "Wire": "jumper", "Breadboard": "breadboard", "Button": "button",
           "LCD": "lcd", "LED": "led", "LED_Matrix": "matrix", "Number_LED": "number led", "Remote": "remote",
           "Resistor": "resistor",
           "sensor": "sensor", "motor": "motor", "lcd": "lcd", "joystick": "joystick", "matrix": "matrix",
           # parts.pt (Dec 11, trained on the Mac): toys instead of lab parts
           "duck": "duck", "bulbasaur": "bulbasaur", "charizard": "charizard", "chikorita": "chikorita"}
CONF = 0.25  # YOLO detections below this confidence are ignored (0.4 until Dec 11: the claw camera shakes while
#              driving and the sensor's confidence drops; only the chased target's label is used, so false hits matter less)

# per part, for the robot's own decisions (what it chases, and the after-pick check); the picture still labels
# anything above CONF. duck: parts.pt calls Bulbasaur and other things "duck" (~1000 duck photos to ~100)
MIN_CONF = {"duck": 0.7}


def overlap(a, b):
    """IoU of two (x, y, w, h) boxes."""
    w = min(a[0] + a[2], b[0] + b[2]) - max(a[0], b[0])
    h = min(a[1] + a[3], b[1] + b[3]) - max(a[1], b[1])
    inter = max(0, w) * max(0, h)
    return inter / (a[2] * a[3] + b[2] * b[3] - inter or 1)


def best_label(dets):
    """One label per object: of boxes that mostly cover each other, keep the most confident."""
    kept = []
    for d in sorted(dets, key=lambda d: -d[1]):
        if all(overlap(d[2], k[2]) < 0.5 for k in kept):
            kept.append(d)
    return kept


def load_yolo(path):
    """Trained YOLO weights -> function(frame) -> [(robot name, confidence, (x, y, w, h))] for the RUNTIME classes.
    Several files, comma-separated (parts.pt,best.pt): each runs on every frame (slower) and best_label merges them."""
    from ultralytics import YOLO  # pip install ultralytics (on the Jetson, JetPack's PyTorch wheel first)
    models = [YOLO(p) for p in path.split(",")]

    def run(frame):
        out = []
        for model in models:
            res = model.predict(frame, conf=CONF, verbose=False)[0]
            for b in res.boxes:
                name = RUNTIME.get(res.names[int(b.cls)])
                if name:
                    x0, y0, x1, y1 = (int(v) for v in b.xyxy[0])
                    out.append((name, float(b.conf), (x0, y0, x1 - x0, y1 - y0)))
        return best_label(out)
    return run


# Ground calibration: where on the floor a pixel is. Clicked at these distances (m) from the floor point under the lens.
GROUND_AT = (0.12, 0.15, 0.20, 0.30, 0.45, 0.60)
# m: near edge of the part -> its middle, as it lies for a pick (half its length toward the robot, arm_sim.SHAPES)
HALF = {"sensor": 0.0225, "motor": 0.035, "lcd": 0.04, "matrix": 0.016, "joystick": 0.017, "servo": 0.01125,
        "duck": 0.015, "bulbasaur": 0.015, "charizard": 0.015}  # toys: guessed, half their depth


def floor_point(ground, u, v, W, H):
    """Pixel -> (metres ahead of the lens, metres to the left) on the floor, or None at or above the horizon."""
    focal = W / 2 / math.tan(HFOV / 2)
    down = ground["tilt"] + math.atan((v - H / 2) / focal)  # this row's angle below level
    if down < 0.02:
        return None
    ahead = ground["h"] / math.tan(down)
    depth = ahead * math.cos(ground["tilt"]) + ground["h"] * math.sin(ground["tilt"])  # along the camera's axis
    return ahead, (W / 2 - u) / focal * depth


def fit_ground(points, W, H):
    """[(distance m, pixel row)] (2 or more) -> camera height and tilt that explain them best: least squares on the rows."""
    focal = W / 2 / math.tan(HFOV / 2)
    h, t = np.meshgrid(np.arange(0.03, 0.40, 0.001), np.radians(np.arange(-5, 70, 0.1)))
    err = sum((H / 2 + focal * np.tan(np.clip(np.arctan2(h, d) - t, -1.4, 1.4)) - v) ** 2 for d, v in points)
    i = np.unravel_index(np.argmin(err), err.shape)
    return {"h": float(h[i]), "tilt": float(t[i]), "err_px": float(math.sqrt(err[i] / len(points)))}


def calibrate_ground(cam):
    """Click the floor at each GROUND_AT distance. Returns the fit, or None if given up."""
    clicks, points, left = [], [], list(GROUND_AT)
    cv2.namedWindow("vision")
    cv2.setMouseCallback("vision", lambda e, x, y, *_: clicks.append(y) if e == cv2.EVENT_LBUTTONDOWN else None)
    while left:
        ok, frame = cam.read()
        if not ok:
            return None
        for _, v in points:
            cv2.line(frame, (0, v), (frame.shape[1], v), (0, 255, 0), 1)
        cv2.putText(frame, f"click the floor {left[0] * 100:.0f} cm from the lens (S: can't see it, Q: quit)", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        cv2.imshow("vision", frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            return None
        if key == ord("s"):
            left.pop(0)
        if clicks:
            points.append((left.pop(0), clicks[0]))
        clicks.clear()
    if len(points) < 3:
        print("need at least 3 points")
        return None
    H, W = frame.shape[:2]
    g = fit_ground(points, W, H)
    print(f"lens {g['h'] * 100:.1f} cm above the floor, tilted {math.degrees(g['tilt']):.1f} deg down, "
          f"fit error {g['err_px']:.1f} px (over 8: click again)")
    near = floor_point(g, W / 2, H - 4, W, H)
    if near:
        print(f"nearest floor it sees: {near[0] * 100:.0f} cm from the lens")
    return g


def classify(w, h, area):
    """'ball' / 'cube' / 'cylinder' / None from a blob's silhouette."""
    fill, aspect = area / (w * h), h / w
    if fill < RECT_FILL:
        return "ball" if SQUARE[0] <= aspect <= SQUARE[1] and fill > 0.65 else None
    if aspect >= TALL:
        return "cylinder"
    return "cube" if aspect >= SQUARE[0] else None


class Detector:
    def __init__(self, cal=None):
        if cal is None:
            cal = json.load(open(CAL_FILE)) if os.path.exists(CAL_FILE) else {}
        self.cal = cal

    def shapes(self):
        return [s for s in self.cal if s not in ("floor", "ground")]

    def ready(self, shape):
        """Can this part's distance be worked out?"""
        return shape in self.cal

    def locate(self, shape, box, W, H):
        """(bearing rad, +ve = left; distance m from the lens) of a box, or None."""
        x, y, w, h = box
        if shape not in self.cal:
            return None
        focal = W / 2 / math.tan(HFOV / 2)
        return math.atan((W / 2 - (x + w / 2)) / focal), self.cal[shape]["k"] * H / h

    def blobs(self, frame):
        """Every object-sized blob not touching the image edge: [(box, label or None, fill, height/width)]."""
        if "floor" not in self.cal:
            return []
        H, W = frame.shape[:2]
        f = self.cal["floor"]
        mask = (_lab_distance(frame, f["lab"]) > f["tol"]).astype(np.uint8) * 255
        mask[:int(H * HORIZON)] = 0
        mask = cv2.morphologyEx(cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8)),
                                cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
        out = []
        for k in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
            area = cv2.contourArea(k)
            x, y, w, h = cv2.boundingRect(k)
            if area < MIN_AREA or x <= 1 or y <= 1 or x + w >= W - 1 or y + h >= H - 1:
                continue
            out.append(((x, y, w, h), classify(w, h, area), area / (w * h), h / w))
        return out

    def find(self, frame, shape, blobs=None):
        """(bearing rad, +ve = left; distance m from the camera; box) of the biggest blob shaped like `shape`, or None.
        blobs: this frame's self.blobs(frame), if already computed (saves a second YOLO run)."""
        H, W = frame.shape[:2]
        mine = [b for b in (self.blobs(frame) if blobs is None else blobs) if b[1] == shape] if self.ready(shape) else []
        if not mine:
            return None
        box = max(mine, key=lambda b: b[0][3])[0]
        where = self.locate(shape, box, W, H)
        return (*where, box) if where else None

    def learn_k(self, frames, shape):
        """Distance constant from the blob nearest the centre, CAL_DIST away: the median box height over `frames`
        (one frame or a list; boxes jitter a few % per frame). False if no frame had a blob."""
        frames = frames if isinstance(frames, list) else [frames]
        hs, labels = [], set()
        for frame in frames:
            H, W = frame.shape[:2]
            blobs = self.blobs(frame)
            if blobs:
                (x, y, w, h), label, fill, aspect = min(blobs, key=lambda b: abs(b[0][0] + b[0][2] / 2 - W / 2))
                hs.append(h / H); labels.add(label)
        if not hs:
            return False
        if labels != {shape}:
            print(f"warning: the centre blob was labelled {sorted(map(str, labels))}, not only {shape}")
        hs.sort()
        med = hs[len(hs) // 2]
        if len(hs) > 1:
            print(f"box height over {len(hs)} frames: {hs[0] * H:.0f}-{hs[-1] * H:.0f} px, median {med * H:.0f} px")
        self.cal[shape] = {"k": med * CAL_DIST}
        return True


class YoloDetector(Detector):
    """Same find / learn_k / draw as Detector, but blobs come from a trained model, not floor segmentation.
    `model` is load_yolo(path) (or any function frame -> [(name, confidence, box)])."""
    def __init__(self, model, cal=None):
        super().__init__(cal)
        self.model = model

    def ready(self, shape):
        return "ground" in self.cal or shape in self.cal

    def find(self, frame, shape, blobs=None):
        blobs = self.blobs(frame) if blobs is None else blobs
        return super().find(frame, shape, [b for b in blobs if b[2] >= MIN_CONF.get(shape, 0)])

    def locate(self, shape, box, W, H):
        """With a ground calibration: from where the box's bottom edge meets the floor (same however the part is turned)."""
        if "ground" not in self.cal:
            return super().locate(shape, box, W, H)
        x, y, w, h = box
        p = floor_point(self.cal["ground"], x + w / 2, y + h, W, H)
        if p is None:
            return None
        ahead, left = p[0] + HALF.get(shape, 0.015), p[1]
        return math.atan2(left, ahead), math.hypot(ahead, left)

    def blobs(self, frame):
        H, W = frame.shape[:2]
        return [((x, y, w, h), name, conf, h / w) for name, conf, (x, y, w, h) in self.model(frame)
                if x > 1 and y > 1 and x + w < W - 1 and y + h < H - 1]  # cut by the image edge: height is wrong


def make_detector(model=None):
    return YoloDetector(load_yolo(model)) if model else Detector()


def draw(frame, det, blobs=None):
    for (x, y, w, h), label, fill, aspect in det.blobs(frame) if blobs is None else blobs:
        cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0) if label else (0, 0, 255), 2)
        txt = f"{label or '?'} ({fill:.2f}, {aspect:.2f})"  # shape detector: fill, height/width; YOLO: confidence, height/width
        where = det.locate(label, (x, y, w, h), frame.shape[1], frame.shape[0]) if label and det.ready(label) else None
        if where:
            txt += f" {where[1] * 100:.0f} cm"
        cv2.putText(frame, txt, (x, max(14, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)


if __name__ == "__main__":
    src = sys.argv[sys.argv.index("--camera") + 1] if "--camera" in sys.argv else "csi"
    cam, det = open_camera(src), make_detector(sys.argv[sys.argv.index("--model") + 1] if "--model" in sys.argv else None)
    target = sys.argv[2] if sys.argv[1:2] == ["calibrate"] and len(sys.argv) > 2 else None
    if target == "ground":
        ground = calibrate_ground(cam)
        if ground:
            det.cal["ground"] = ground
            json.dump(det.cal, open(CAL_FILE, "w"), indent=1)
            print("saved")
        sys.exit()
    while True:
        ok, frame = cam.read()
        if not ok:
            sys.exit("no camera frame: check the camera and --camera")
        raw = frame.copy()
        draw(frame, det)
        if target == "floor":
            cv2.putText(frame, "bare floor only in view, SPACE", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        elif target:
            cv2.putText(frame, f"{target} {CAL_DIST * 100:.0f} cm away, centred, SPACE", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        cv2.imshow("vision", frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        if target and key == ord(" "):
            if target == "floor":
                det.cal["floor"] = learn_floor(raw)
                done = True
            elif "floor" not in det.cal and not isinstance(det, YoloDetector):
                print("calibrate the floor first: python3 scripts/vision.py calibrate floor")
                break
            else:
                frames = [raw] + [f for ok, f in (cam.read() for _ in range(14)) if ok]  # ~0.5 s: hold still
                done = det.learn_k(frames, target)
            if done:
                json.dump(det.cal, open(CAL_FILE, "w"), indent=1)
                print(f"saved {target}: {det.cal[target]}")
                target = None
            else:
                print("no object found: plainer floor, better light, or the object is touching the image edge")
