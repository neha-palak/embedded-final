"""Teach the detector a part: photos from the robot camera, boxed automatically (no Roboflow).

~/envs/robot/bin/python scripts/teach.py sensor     # then motor, lcd, joystick (a folder name = a class)
~/envs/robot/bin/python scripts/teach.py other      # things that are NOT targets (wires, boards): never boxed in training
Robot standing still on the floor. Click the camera window, then:
  B      nothing but bare floor in view: remember it (again whenever the robot or the light moves)
  SPACE  save (put the part down, hand out of the picture, green box tight round the part)
  A      auto-save on / off: saves by itself each time the part has been moved and left still
  U      delete the last photo      [ / ]  move the ignore line up / down       q  quit
Anything above the line is ignored (people, chairs); a box touching the picture's edge (your arm) isn't saved.
Photos, masks and YOLO boxes go to robot_photos/teach/<name>/ (git-ignored). Then: training/train_parts.py
"""
import os, re, sys, time

import cv2
import numpy as np

import vision

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "robot_photos", "teach")
TOL = 16          # Lab colour difference (brightness counted half, against shadows) that counts as "not floor"
MIN_AREA = 250    # px


def lab(img):
    p = cv2.cvtColor(cv2.GaussianBlur(img, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    p[..., 0] *= 0.5
    return p


def part_mask(frame, bg, line):
    """(mask, box) of the thing that wasn't in bg, below row `line`; (mask, None) if nothing or it's cut by the edge."""
    d = lab(frame) - lab(bg)
    d -= np.median(d[line:], axis=(0, 1))  # auto-exposure / white balance drift
    m = (np.sqrt((d ** 2).sum(axis=2)) > TOL).astype(np.uint8)
    m[:line] = 0
    m = cv2.morphologyEx(cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)),
                         cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
    n, lbl, stats, _ = cv2.connectedComponentsWithStats(m)
    if n < 2:
        return m * 0, None
    big = 1 + int(np.argmax(stats[1:, 4]))
    keep = cv2.dilate((lbl == big).astype(np.uint8), np.ones((31, 31), np.uint8))  # plus bits close to it
    m = np.isin(lbl, [i for i in range(1, n) if stats[i, 4] > 40 and (keep[lbl == i]).any()]).astype(np.uint8)
    x, y, w, h = cv2.boundingRect(m)
    H, W = m.shape
    ok = m.sum() >= MIN_AREA and x > 1 and y > line and x + w < W - 1 and y + h < H - 1 and w * h < 0.35 * W * H
    return m * 255, (x, y, w, h) if ok else None


if __name__ == "__main__":
    if len(sys.argv) < 2 or not re.fullmatch("[a-z]+", sys.argv[1]):
        sys.exit(__doc__)
    name = sys.argv[1]
    folder, floor = os.path.join(ROOT, name), os.path.join(ROOT, "floor")
    os.makedirs(folder, exist_ok=True); os.makedirs(floor, exist_ok=True)
    cam, bg, line, auto, saved, still, last, prev = vision.open_camera(sys.argv[sys.argv.index("--camera") + 1] if "--camera" in sys.argv else "csi"), None, 120, False, [], 0, None, None
    total = len([f for f in os.listdir(folder) if f.endswith(".jpg")])
    while True:
        ok, frame = cam.read()
        if not ok:
            sys.exit("no camera frame: is another program using the camera?")
        view, box = frame.copy(), None
        if bg is not None:
            mask, box = part_mask(frame, bg, line)
            if box:
                x, y, w, h = box
                cv2.rectangle(view, (x, y), (x + w, y + h), (0, 255, 0), 2)
        # still = frames the box has stayed put; a new auto photo needs a spot or size different from the last one's
        moved = lambda a, b: a is None or b is None or max(abs(p - q) for p, q in zip(a, b)) > 8
        still = still + 1 if box and not moved(box, prev) else 0
        prev = box
        cv2.line(view, (0, line), (view.shape[1], line), (255, 120, 0), 1)
        txt = f"{name}: {total}  {'AUTO' if auto else 'SPACE saves'}" if bg is not None else "empty floor, then press B"
        cv2.putText(view, txt, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
        cv2.putText(view, txt, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.imshow("teach", view)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        elif key == ord("b"):
            bg = np.median([f for ok, f in (cam.read() for _ in range(15)) if ok], axis=0).astype(np.uint8)
            cv2.imwrite(os.path.join(floor, f"floor_{time.time_ns()}.jpg"), bg)
        elif key == ord("a"):
            auto = not auto
        elif key in (ord("["), ord("]")):
            line = int(np.clip(line + (10 if key == ord("]") else -10), 0, 400))
        elif key == ord("u") and saved:
            for p in saved.pop():
                os.remove(p)
            total -= 1; last = None
        if box and (key == ord(" ") or (auto and still > 15 and moved(box, last))):
            stem, (x, y, w, h), (H, W) = os.path.join(folder, f"{name}_{time.time_ns()}"), box, mask.shape
            cv2.imwrite(stem + ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
            cv2.imwrite(stem + "_mask.png", mask)
            with open(stem + ".txt", "w") as f:
                f.write(f"{(x + w / 2) / W:.6f} {(y + h / 2) / H:.6f} {w / W:.6f} {h / H:.6f}\n")
            saved.append([stem + ".jpg", stem + "_mask.png", stem + ".txt"])
            total += 1; last = box; still = 0
            print(f"{name}: {total}")
