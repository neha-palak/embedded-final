"""Camera detector: finds the named object by colour, returns (bearing, distance) for robot.py.

python3 scripts/vision.py calibrate ball   # ball 30 cm in front of the camera, inside the box; press SPACE
python3 scripts/vision.py                  # live view: every calibrated object with its bearing and distance
add `--camera csi` for a CSI ribbon camera on the Jetson (default: USB camera 0)

Calibration learns each object's colour (HSV range) and a size-to-distance constant from one view at a
known distance, so no colour or focal length is hard-coded. Objects need clearly different colours.
Distance comes from the object's HEIGHT in the image: a cube seen corner-on looks up to 41% wider, but
no taller. Both windows need a display (a monitor on the Jetson, or run them on a laptop).
"""
import json, math, os, sys

import cv2
import numpy as np

CAL_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "vision_cal.json")
HFOV = math.radians(62)  # camera's horizontal field of view (datasheet); only used for the bearing
CAL_DIST = 0.30          # m: where the object sits during calibration
MIN_AREA = 150           # px: smaller blobs are noise


def open_camera(src="0"):
    if src == "csi":  # Jetson CSI camera through GStreamer
        pipe = ("nvarguscamerasrc ! video/x-raw(memory:NVMM),width=1280,height=720,framerate=30/1 ! "
                "nvvidconv ! video/x-raw,format=BGRx,width=640,height=360 ! videoconvert ! "
                "video/x-raw,format=BGR ! appsink drop=1")
        return cv2.VideoCapture(pipe, cv2.CAP_GSTREAMER)
    cam = cv2.VideoCapture(int(src))
    cam.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    return cam


def mask_for(hsv, c):
    lo, hi = np.array(c["lo"]), np.array(c["hi"])
    if lo[0] <= hi[0]:
        m = cv2.inRange(hsv, lo, hi)
    else:  # hue wraps past 180 (reds)
        m = cv2.inRange(hsv, lo, np.array([179, hi[1], hi[2]])) | cv2.inRange(hsv, np.array([0, lo[1], lo[2]]), hi)
    return cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))


def blob(frame, c):
    """Bounding box (x, y, w, h) of the biggest blob of this colour, or None."""
    cnts, _ = cv2.findContours(mask_for(cv2.cvtColor(frame, cv2.COLOR_BGR2HSV), c),
                               cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cnts = [k for k in cnts if cv2.contourArea(k) >= MIN_AREA]
    return cv2.boundingRect(max(cnts, key=cv2.contourArea)) if cnts else None


def learn(frame, box):
    """Colour range + distance constant from an object filling `box` (x, y, w, h), CAL_DIST away."""
    x, y, w, h = box
    hsv = cv2.cvtColor(frame[y:y + h, x:x + w], cv2.COLOR_BGR2HSV).reshape(-1, 3).astype(int)
    hue = hsv[:, 0]
    shift = 90 if np.percentile(hue, 95) - np.percentile(hue, 5) > 90 else 0  # reds straddle 0/180
    hs = (hue + shift) % 180
    lo_h, hi_h = (np.percentile(hs, 5) - 8 - shift) % 180, (np.percentile(hs, 95) + 8 - shift) % 180
    c = {"lo": [int(lo_h), max(0, int(np.percentile(hsv[:, 1], 5)) - 40), max(0, int(np.percentile(hsv[:, 2], 5)) - 60)],
         "hi": [int(hi_h), 255, 255]}
    found = blob(frame, c)
    if not found:
        return None
    c["k"] = found[3] / frame.shape[0] * CAL_DIST  # (height as a fraction of the frame) x distance
    return c


class Detector:
    def __init__(self, cal=None):
        if cal is None:
            cal = json.load(open(CAL_FILE)) if os.path.exists(CAL_FILE) else {}
        self.cal = cal

    def find(self, frame, shape):
        """(bearing rad, +ve = left; distance m from the camera; box) or None."""
        c = self.cal.get(shape)
        b = blob(frame, c) if c else None
        if not b:
            return None
        x, y, w, h = b
        focal = frame.shape[1] / 2 / math.tan(HFOV / 2)
        bearing = math.atan((frame.shape[1] / 2 - (x + w / 2)) / focal)
        return bearing, c["k"] * frame.shape[0] / h, b


if __name__ == "__main__":
    src = sys.argv[sys.argv.index("--camera") + 1] if "--camera" in sys.argv else "0"
    cam, det = open_camera(src), Detector()
    shape = sys.argv[2] if sys.argv[1:2] == ["calibrate"] and len(sys.argv) > 2 else None
    while True:
        ok, frame = cam.read()
        if not ok:
            sys.exit("no camera frame: check the camera and --camera")
        H, W = frame.shape[:2]
        if shape:
            box = (W // 2 - W // 12, H // 2 - H // 12, W // 6, H // 6)  # sample inside the object only
            cv2.rectangle(frame, box[:2], (box[0] + box[2], box[1] + box[3]), (255, 255, 255), 2)
            cv2.putText(frame, f"{shape} {CAL_DIST * 100:.0f} cm away, fill the box, SPACE", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        for name in det.cal:
            hit = det.find(frame, name)
            if hit:
                b, d, (x, y, w, h) = hit
                cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
                cv2.putText(frame, f"{name} {math.degrees(b):+.0f} deg {d * 100:.1f} cm", (x, y - 6),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
        cv2.imshow("vision", frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        if shape and key == ord(" "):
            c = learn(frame, box)
            if c:
                det.cal[shape] = c
                json.dump(det.cal, open(CAL_FILE, "w"), indent=1)
                print(f"saved {shape}: {c}")
                shape = None
            else:
                print("couldn't find it again: better light, or a plainer background")
