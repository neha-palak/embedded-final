"""Merge YOLO-format datasets (Roboflow "YOLOv8" exports) into one, matching classes by NAME.

python3 training/merge.py "Trainable_IoT_Dataset/Trainable IoT-3" "Trainable_IoT_Dataset/DC Motor"
python3 training/merge.py ... "my_photos:5"     # ":5" repeats that dataset 5x (small sets of your own robot-camera photos)

Writes training/data/ (images, labels, data.yaml). Polygon labels (segmentation exports) become boxes. Keeps
every class from every source, so unlabelled neighbours in a photo don't become "background"; the robot's
runtime filter (RUNTIME in vision.py) picks the ones it targets. Upload training/data/ to Colab for train.py.
"""
import os, re, shutil, sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "data")
SPLITS = {"train": "train", "valid": "val", "test": "test"}  # source folder -> output folder


def names_of(src):
    return eval(re.search(r"names:\s*(\[.*\])", open(os.path.join(src, "data.yaml")).read()).group(1))


def box(parts):
    """YOLO label line (class x y w h, or class x1 y1 x2 y2 ... polygon) -> (class, x, y, w, h)."""
    c, v = int(parts[0]), [float(p) for p in parts[1:]]
    if len(v) == 4:
        return (c, *v)
    xs, ys = v[0::2], v[1::2]
    return c, (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, max(xs) - min(xs), max(ys) - min(ys)


def merge(sources):
    shutil.rmtree(OUT, ignore_errors=True)
    classes, count = [], {}
    for n, spec in enumerate(sources):
        src, _, rep = spec.partition(":")
        src, rep = src.rstrip("/"), int(rep or 1)
        local = names_of(src)
        for name in local:
            if name not in classes:
                classes.append(name)
        remap = [classes.index(name) for name in local]
        for sp, out in SPLITS.items():
            imgs = os.path.join(src, sp, "images")
            if not os.path.isdir(imgs):
                continue
            os.makedirs(os.path.join(OUT, out, "images"), exist_ok=True)
            os.makedirs(os.path.join(OUT, out, "labels"), exist_ok=True)
            for f in os.listdir(imgs):
                stem, ext = os.path.splitext(f)
                lab = os.path.join(src, sp, "labels", stem + ".txt")
                if not os.path.exists(lab):
                    continue
                lines = [box(l.split()) for l in open(lab) if l.strip()]
                for r in range(rep if out == "train" else 1):  # repeat only in train
                    tag = f"s{n}r{r}_{stem}"
                    shutil.copy(os.path.join(imgs, f), os.path.join(OUT, out, "images", tag + ext))
                    with open(os.path.join(OUT, out, "labels", tag + ".txt"), "w") as o:
                        for c, x, y, w, h in lines:
                            o.write(f"{remap[c]} {x:.6f} {y:.6f} {w:.6f} {h:.6f}\n")
                count[(src, out)] = count.get((src, out), 0) + 1
    with open(os.path.join(OUT, "data.yaml"), "w") as f:
        f.write("train: train/images\nval: val/images\ntest: test/images\n"
                f"nc: {len(classes)}\nnames: {classes}\n")
    for (src, out), k in count.items():
        print(f"{os.path.basename(src):25s} {out:6s} {k} images")
    print(f"{len(classes)} classes -> {OUT}")


if __name__ == "__main__":
    merge(sys.argv[1:] or sys.exit(__doc__))
