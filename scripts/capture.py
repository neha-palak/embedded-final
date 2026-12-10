"""Take training photos with the robot's own camera (the same 640x480, flipped picture the detector sees).

python3 scripts/capture.py sensor        # photos go to robot_photos/sensor/  (any name: motor, both, empty, kit, ...)
  SPACE  save a photo          q  quit
Move or turn the part between photos; vary the distance (15-60 cm) and the spot in the picture. Upload the folders to
Roboflow, box the parts with the training class names (DC-Motor, Ultrasonic_Sensor, Servo_Engine, ...), export YOLOv8,
then on the Mac: python3 training/merge.py "Trainable_IoT_Dataset/Trainable IoT-3" "<export folder>:5"
robot_photos/ is git-ignored.
"""
import os, sys, time

import cv2

import vision

if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "robot_photos", sys.argv[1])
    os.makedirs(folder, exist_ok=True)
    count = len(os.listdir(folder))
    cam = vision.open_camera()
    while True:
        ok, frame = cam.read()
        if not ok:
            sys.exit("no camera frame: is another program (vision.py, main.py) using the camera?")
        view = frame.copy()
        cv2.putText(view, f"{sys.argv[1]}: {count} saved   SPACE save, q quit", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        cv2.imshow("capture", view)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        if key == ord(" "):
            path = os.path.join(folder, f"{sys.argv[1]}_{time.strftime('%H%M%S')}_{count:03d}.jpg")
            cv2.imwrite(path, frame)  # the clean frame, without the text
            count += 1
            print("saved", path)
