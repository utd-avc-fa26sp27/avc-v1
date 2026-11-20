
import os, glob, shutil, collections, sys

ROOT = os.path.dirname(os.path.abspath(__file__))
BASE = "/home/sigma/Desktop/Training"   # only used on your computer
COLORS = ["black", "blue", "red", "yellow"]
IMG = os.path.join(ROOT, "data", "images", "Train")
LBL = os.path.join(ROOT, "data", "labels", "Train")
os.makedirs(IMG, exist_ok=True)
os.makedirs(LBL, exist_ok=True)

# 1. Build the dataset from your folders (skipped if they don't exist, e.g. on Colab)
if os.path.isdir(BASE):
    for c in COLORS:
        ann = os.path.join(BASE, "Annotations", c)
        pics = os.path.join(BASE, "Pictures", f"{c}-cube")
        if not os.path.isdir(ann):
            print("skipping (no annotations):", c)
            continue
        for f in glob.glob(os.path.join(ann, "labels", "Train", "*.txt")):
            shutil.copy(f, LBL)
        shutil.copy(os.path.join(ann, "Train.txt"), os.path.join(ROOT, f"Train_{c}.txt"))
        for f in sorted(glob.glob(os.path.join(pics, "*"))):
            name = os.path.basename(f)
            stem, ext = os.path.splitext(name)
            if ext.lower() in (".jpg", ".jpeg"):
                shutil.copy(f, os.path.join(IMG, stem + ".jpg"))   # fixes .JPG -> .jpg
            elif ext.lower() == ".heic":
                try:
                    import pillow_heif
                    from PIL import Image, ImageOps
                    pillow_heif.register_heif_opener()
                    im = ImageOps.exif_transpose(Image.open(f)).convert("RGB")
                    im.save(os.path.join(IMG, name + ".jpg"), quality=95)  # IMG_0001.HEIC -> IMG_0001.HEIC.jpg
                except Exception as e:
                    print("could not convert", name, e)
            else:
                print("ignored", name)

# 2. Check files, split per color, write lists and data.yaml
train, val = [], []
for lst in sorted(glob.glob(os.path.join(ROOT, "Train_*.txt"))):
    names = sorted(os.path.basename(l.strip()) for l in open(lst) if l.strip())
    ok, counts = [], collections.Counter()
    for n in names:
        img = os.path.join(IMG, n)
        lab = os.path.join(LBL, os.path.splitext(n)[0] + ".txt")
        if not (os.path.exists(img) and os.path.exists(lab)):
            print("MISSING:", n, "(image)" if not os.path.exists(img) else "(label)")
            continue
        ok.append(img)
        for line in open(lab):
            if line.strip():
                counts[line.split()[0]] += 1
    print(os.path.basename(lst), len(ok), "of", len(names), "ok; class counts:", dict(counts))
    v = {p for i, p in enumerate(ok) if (i // 6) % 6 == 5}   # hold out blocks of consecutive files
    val += sorted(v)
    train += [p for p in ok if p not in v]

if not train:
    sys.exit("No usable images found. Check the MISSING lines above.")

open(os.path.join(ROOT, "Train.txt"), "w").write("\n".join(train) + "\n")
open(os.path.join(ROOT, "Val.txt"), "w").write("\n".join(val) + "\n")
open(os.path.join(ROOT, "data.yaml"), "w").write(
    f"path: {ROOT}\ntrain: {ROOT}/Train.txt\nval: {ROOT}/Val.txt\n"
    "names:\n  0: die-black\n  1: die-yellow\n  2: die-blue\n  3: die-red\n"
)
print(len(train), "train /", len(val), "val")

# 3. Train (use --no-train to only build the dataset)
if "--no-train" in sys.argv:
    sys.exit()
import torch
from ultralytics import YOLO
if not torch.cuda.is_available():
    print("WARNING: no GPU found, training will be very slow")

# Small batch and few workers so it fits in the Jetson Orin's shared 8 GB of memory.
# On Colab or a bigger GPU you can raise these (e.g. batch=16, workers=8).
YOLO("yolo11n.pt").train(
    data=os.path.join(ROOT, "data.yaml"),
    epochs=100,
    imgsz=960,
    batch=4,
    workers=2,
    project=os.path.join(ROOT, "runs"),
    name="dice",
    exist_ok=True,
)
