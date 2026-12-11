"""Pull some figurines (images + YOLO boxes) out of a downloaded detection zip or unzipped folder, for train_parts.py.

python3 training/figurines.py ~/Downloads/archive.zip                 # bulbasaur and charizard
python3 training/figurines.py ~/Downloads/archive.zip chikorita ...   # others
python3 training/figurines.py ~/Downloads/ducks.zip duck              # a Roboflow "YOLOv8" export with one class

Copies into robot_photos/web/<name>/ (git-ignored). Species come from a folder or file name (bulbasaur_17.png), else
from the class names in the .yaml / classes.txt. (pokemon-1000-yolo's class numbers don't match its yaml.)
"""
import os, random, re, shutil, sys, zipfile

WEB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "robot_photos", "web")
IMG = (".jpg", ".jpeg", ".png")
MAX = 1000  # images per species, picked at random


def class_names(text):
    """{id: name} from a data.yaml (inline list, "0: x" or "- x" lines) or a classes.txt."""
    m = re.search(r"names:\s*\[(.*?)\]", text, re.S)
    if m:
        items = m.group(1).split(",")
    else:
        body = text.split("names:", 1)[-1]
        items = re.findall(r"^\s*(?:-|\d+\s*:)\s*(.+)$", body, re.M) or body.split()
    return {i: n.strip().strip("'\"").lower() for i, n in enumerate(items) if n.strip()}


def extract(path, wanted, out=WEB):
    if os.path.isdir(path):
        files = sorted(os.path.relpath(os.path.join(d, f), path) for d, _, fs in os.walk(path) for f in fs)
        def read(f):
            with open(os.path.join(path, f), "rb") as o:
                return o.read()
    else:
        z = zipfile.ZipFile(path)
        files, read = [f for f in z.namelist() if not f.endswith("/")], z.read
    names = {}
    for f in files:
        if f.endswith((".yaml", ".yml")) or f.endswith("classes.txt"):
            names = class_names(read(f).decode("utf-8", "ignore")) or names
    key = lambda f: "/" + os.path.splitext(f)[0].replace("images/", "labels/")
    labels = {key(f): f for f in files if f.endswith(".txt")}
    count = dict.fromkeys(wanted, 0)
    for f in random.Random(0).sample(files, len(files)):
        if not f.lower().endswith(IMG) or key(f) not in labels:
            continue
        parts = f.lower().split("/")
        named = next((w for w in wanted if w in parts[:-1] or re.match(w + r"_\d", parts[-1])), None)
        found = {}
        for line in read(labels[key(f)]).decode().splitlines():
            p = line.split()
            if len(p) == 5:
                # a one-class dataset asked for one name (rubber ducks): whatever it calls the class
                name = named or (wanted[0] if len(names) == len(wanted) == 1 else names.get(int(p[0])))
                if name in wanted:
                    found.setdefault(name, []).append(" ".join(p[1:]))
        for name, boxes in found.items():
            if count[name] >= MAX:  # keep a big set from drowning the others
                continue
            d = os.path.join(out, name)
            if not count[name]:
                shutil.rmtree(d, ignore_errors=True)
                os.makedirs(d)
            stem = os.path.join(d, f"web_{name}_{count[name]}")
            with open(stem + os.path.splitext(f)[1].lower(), "wb") as o:
                o.write(read(f))
            with open(stem + ".txt", "w") as o:
                o.write("\n".join(boxes) + "\n")
            count[name] += 1
    print(count, "->", os.path.abspath(out))
    if not all(count.values()):
        print("Something is missing. First files:", *files[:15], sep="\n  ")
    return count


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    extract(sys.argv[1], sys.argv[2:] or ["bulbasaur", "charizard"])
