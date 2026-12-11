"""Train the detector on the robot camera's own photos (scripts/teach.py), on the Jetson's GPU.

~/envs/robot/bin/python training/train_parts.py            # -> parts.pt in the repo root (best.pt is left alone)
Photos: 1 in 5 is held out to score the model. The rest are used as they are and also cut out and pasted, at random
sizes and spots, on photos of the bare floor, with the "other" parts pasted unboxed so the model learns to ignore them.
Downloaded images in robot_photos/web/ (training/figurines.py) are added as they are; they also score a class that has
no teach.py photos yet (that score says nothing about the robot camera).
"""
import glob, os, random, shutil, sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TEACH = os.path.join(HERE, "..", "robot_photos", "teach")
DATA = os.path.join(HERE, "data_parts")
WEB = os.path.join(HERE, "..", "robot_photos", "web")
opt = lambda n, d: int(sys.argv[sys.argv.index(n) + 1]) if n in sys.argv else d


def cut(jpg):
    """The part alone: (pixels, mask) cropped to its box."""
    img, m = cv2.imread(jpg), cv2.imread(jpg[:-4] + "_mask.png", 0)
    x, y, w, h = cv2.boundingRect(m)
    return img[y:y + h, x:x + w], m[y:y + h, x:x + w]


def paste(img, part, boxes, rng):
    """Paste part somewhere on img, resized / turned / relit, off the other boxes. Returns its box or None."""
    p, m = part
    s, a = rng.uniform(0.45, 1.4), rng.uniform(-20, 20)
    h, w = p.shape[:2]
    R = cv2.getRotationMatrix2D((w / 2, h / 2), a, s)
    W2, H2 = int(abs(R[0, 0]) * w + abs(R[0, 1]) * h) + 2, int(abs(R[0, 1]) * w + abs(R[0, 0]) * h) + 2
    R[:, 2] += W2 / 2 - w / 2, H2 / 2 - h / 2
    p, m = cv2.warpAffine(p, R, (W2, H2), borderMode=cv2.BORDER_REPLICATE), cv2.warpAffine(m, R, (W2, H2))
    if rng.random() < 0.5:
        p, m = p[:, ::-1], m[:, ::-1]
    x, y, w, h = cv2.boundingRect((m > 127).astype(np.uint8))
    p, m = p[y:y + h, x:x + w], m[y:y + h, x:x + w]
    H, W = img.shape[:2]
    if w < 10 or h < 10 or w >= W - 4 or h >= H * 0.7:
        return None
    for _ in range(20):
        x, y = rng.randint(2, W - w - 2), rng.randint(int(H * 0.2), H - h - 2)
        if all(x + w < bx or bx + bw < x or y + h < by or by + bh < y for bx, by, bw, bh in boxes):
            k = cv2.GaussianBlur(m, (3, 3), 0)[..., None] / 255.0
            lit = np.clip(p * rng.uniform(0.75, 1.25), 0, 255)
            img[y:y + h, x:x + w] = (img[y:y + h, x:x + w] * (1 - k) + lit * k).astype(np.uint8)
            return x, y, w, h
    return None


def build(n_synth):
    rng = random.Random(0)
    shutil.rmtree(DATA, ignore_errors=True)
    for sp in ("train", "val"):
        os.makedirs(os.path.join(DATA, sp, "images")); os.makedirs(os.path.join(DATA, sp, "labels"))
    photos = {d: sorted(glob.glob(os.path.join(TEACH, d, "*.jpg"))) for d in (sorted(os.listdir(TEACH)) if os.path.isdir(TEACH) else [])}
    floors, other = photos.pop("floor", []), [cut(j) for j in photos.pop("other", [])]
    photos = {d: js for d, js in photos.items() if js}
    web = {os.path.basename(d): sorted(j for j in glob.glob(os.path.join(d, "*")) if not j.endswith(".txt"))
           for d in glob.glob(os.path.join(WEB, "*"))}
    if not web and (not photos or not floors):
        sys.exit("no photos yet: run scripts/teach.py first")
    names = sorted(set(photos) | set(web))
    print({d: len(js) for d, js in photos.items()}, f"{len(floors)} floors, {len(other)} other,",
          "web", {d: len(js) for d, js in web.items()})
    cuts = {}

    def save(sp, stem, img, rows):
        cv2.imwrite(os.path.join(DATA, sp, "images", stem + ".jpg"), img)
        with open(os.path.join(DATA, sp, "labels", stem + ".txt"), "w") as f:
            f.writelines(f"{c} {t}\n" for c, t in rows)

    for c, d in enumerate(names):
        for i, j in enumerate(web.get(d, [])):
            with open(os.path.splitext(j)[0] + ".txt") as f:
                rows = [(c, t) for t in f.read().splitlines()]
            sp = "val" if i % 5 == 4 and d not in photos else "train"
            save(sp, os.path.basename(os.path.splitext(j)[0]), cv2.imread(j), rows)
        for i, j in enumerate(photos.get(d, [])):
            rows, stem, img = [(c, open(j[:-4] + ".txt").read().strip())], os.path.basename(j)[:-4], cv2.imread(j)
            if i % 5 == 4:
                save("val", stem, img, rows)
            else:
                for r in range(3):
                    save("train", f"{stem}_r{r}", img, rows)
                cuts.setdefault(d, []).append(cut(j))
    for k, j in enumerate(floors):  # bare floor: nothing to find
        save("train", f"floor{k}", cv2.imread(j), [])
    bases = [cv2.imread(j) for j in floors]
    for n in range(n_synth if bases and cuts else 0):
        img, taken, rows = rng.choice(bases).copy(), [], []
        if rng.random() < 0.5:
            img = img[:, ::-1].copy()
        for _ in range(rng.randint(0, 3) if other else 0):
            b = paste(img, rng.choice(other), taken, rng)
            taken += [b] if b else []
        for d in rng.sample(sorted(cuts), rng.randint(0 if n % 8 == 0 else 1, len(cuts))):
            b = paste(img, rng.choice(cuts[d]), taken, rng)
            if b:
                taken.append(b)
                x, y, w, h = b
                H, W = img.shape[:2]
                rows.append((names.index(d), f"{(x + w / 2) / W:.6f} {(y + h / 2) / H:.6f} {w / W:.6f} {h / H:.6f}"))
        save("train", f"synth{n}", img, rows)
    with open(os.path.join(DATA, "data.yaml"), "w") as f:
        f.write(f"path: {DATA}\ntrain: train/images\nval: val/images\nnc: {len(names)}\nnames: {names}\n")


if __name__ == "__main__":
    build(opt("--synth", 900))
    if "--build-only" not in sys.argv:
        from ultralytics import YOLO
        import torch
        model = YOLO(os.path.join(HERE, "..", "best.pt"))  # starts from what it already knows about lab parts
        # freeze=10: keep the backbone, so a few dozen photos can't wreck it and training is fast
        model.train(data=os.path.join(DATA, "data.yaml"), epochs=opt("--epochs", 25), imgsz=640, batch=8, freeze=10,
                    device=0 if torch.cuda.is_available() else "mps" if torch.backends.mps.is_available() else "cpu",
                    workers=2, plots=False, close_mosaic=5, project=os.path.join(HERE, "runs"), name="parts", exist_ok=True)
        out = os.path.abspath(os.path.join(HERE, "..", "parts.pt"))
        shutil.copy(model.trainer.best, out)
        r = YOLO(out).val(data=os.path.join(DATA, "data.yaml"), plots=False, verbose=True)
        print(f"saved {out}: mAP50 {r.box.map50:.2f} on the held-out photos")
