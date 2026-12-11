"""Measure how fast the base really drives, for the blind finish (robot.py BLIND). THE ROBOT DRIVES FORWARD.

python3 scripts/creep.py     # on the floor, 50 cm clear ahead: drives 1 s, you type the cm it moved; saves drive_cal.json
"""
import json, time

import drive
from main import CREEP_FILE
from robot import BLIND_CMD

SECS = 1.0

if __name__ == "__main__":
    tracks = drive.Tracks()
    try:
        input("mark where the front of the robot is, clear 50 cm ahead, then press Enter (it will drive) ")
        tracks.set(BLIND_CMD, BLIND_CMD)
        time.sleep(SECS)
        tracks.stop()
        cm = float(input("how many cm did it move? "))
        if not 2 < cm < 80:
            raise SystemExit("that doesn't look right: not saved")
        json.dump({"speed": cm / 100 / SECS}, open(CREEP_FILE, "w"))
        print(f"saved: {cm / SECS:.1f} cm/s")
    finally:
        tracks.estop()
        tracks.close()
