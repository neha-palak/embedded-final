"""Fine-tune a small pretrained YOLO on the merged dataset (run on a GPU: free Colab is enough, ~20-40 min).

Colab:  zip training/data -> upload -> unzip, then
        !pip install ultralytics
        !python train.py data/data.yaml        # writes runs/detect/train/weights/best.pt
On the university cluster: see gpu_job.sh. Download best.pt into scripts/ (git-ignored) and run the robot with  --model scripts/best.pt
Faster on the Jetson afterwards (once, on the Jetson):  yolo export model=best.pt format=engine half=True
and pass the .engine file to --model instead.
Retrain whenever you add photos: python3 training/merge.py <sources> "my_photos:5", then run this again.
"""
import sys

from ultralytics import YOLO

if __name__ == "__main__":
    # yolov8n: smallest, fast enough on an Orin Nano; use yolov8s for more accuracy if frame rate allows
    # plots=False: the plots need a font download, which fails on a cluster node without internet
    name = sys.argv[sys.argv.index("--name") + 1] if "--name" in sys.argv else "train"
    YOLO("yolov8n.pt").train(data=sys.argv[1] if len(sys.argv) > 1 and sys.argv[1] != "--name" else "data/data.yaml",
                             epochs=50, imgsz=640, batch=16, plots=False, name=name)
