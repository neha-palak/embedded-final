# Remaining work

As of Dec 9, 2026 (early morning). Demo: Thursday Dec 10.

Current pins: shoulder servo 15, wrist roll servo 32, claw servo 33 (hardware PWM, 200 Hz); track speed 16 / 18
(software PWM), direction 29 / 31, STBY 7. YOLO runs only under `~/envs/robot/bin/python`.

## 1. Arm silent during the pick (top priority)

The bench run of `main.py` went words → camera → stop → "picking motor at 21.0 cm", but the servos made no sound.
The code did send pulses to pins 15 / 32 / 33 (both Python environments pick `JetsonServos`), so check power and wiring.

- [ ] Servo supply switched on; signal wires on shoulder 15, wrist 32, claw 33; servo ground joined to a Jetson GND
- [ ] `python3 scripts/arm.py test`: claw, then wrist, then shoulder should each move or hum
- [ ] Repeat the bench pick (`~/envs/robot/bin/python scripts/main.py --model best.pt`, type `robot`, `motor`, slide the
      motor in to about 12 cm from the lens, centred) and confirm the arm visibly picks

## 2. Arm hardware

- [ ] Wrist roll on pin 32: never tested (`python3 scripts/servo15.py --pin 32`). Does it stop at each step, or keep
      turning (continuous-rotation servo)?
- [ ] Claw calibration: pulse for fully open and for fingers just touching (`python3 scripts/servo15.py --pin 33 <us>`).
      It currently opens past its end stop (722 us)
- [ ] Shoulder calibration: pulse where the arm is level (`--pin 15 <us>`). Wrist: pulse for the pick orientation.
      Then set `CAL` in `scripts/arm.py`
- [ ] Measure the arm (pivot height and position, claw finger length), update `scripts/arm.py`, run
      `python3 simulations/arm_sim.py` and `python3 test_robot.py`

## 3. Tracks

- [ ] Fit the tracks; robot lifted, `python3 scripts/drive.py`: first test of pins 16 / 18 (software PWM).
      Each side forward and back, speed ramp, STBY stop
- [ ] TB6612 PWMA and PWMB tied high; swap a motor's two wires if its track runs backwards

## 4. Pi camera (Dec 10)

- [x] Which model: v2 (IMX219), connected Dec 9 and detected (sensor-id 0)
- [x] Connected and checked: `--camera csi` gives 640x480 at 30 fps in both Pythons. The pipeline now asks for sensor
      mode 3 (1640x1232, full sensor, 62 deg); the old 1280x720 request ran a ~39 deg centre crop (bearings 1.6x off)
- [ ] Mount tilted down to see the floor 20-30 cm ahead; measure lens distance ahead of the chassis centre, set `CAM_X`
      in `scripts/main.py` (now a 10 cm guess)
- [ ] Recalibrate each demo object at 30 cm (`~/envs/robot/bin/python scripts/vision.py calibrate <part> --model best.pt`,
      space saves the median of 15 frames) and check the label reads about 30 cm

## 5. Detection quality

- [ ] 40-60 photos per part from the Pi camera, including the sensor's back and the motor from several angles; label in
      Roboflow, retrain on the university GPU (`training/gpu_job.sh`), copy the new `best.pt` to the Jetson.
      Fixes motor / sensor mix-ups and the flicker at distance
- [ ] Optional quick fix: higher confidence threshold for "motor" only

## 6. Power

- [ ] "System throttled due to overcurrent" (38 events on Dec 9). Check nothing, servos especially, draws from the
      Jetson's 5 V pins. Counter test: `watch -n 1 cat /sys/class/hwmon/hwmon4/oc3_event_cnt` while the arm moves

## 7. Full runs (before the demo)

- [ ] Floor runs with `main.py` from a few starting spots, for each demo object
- [ ] Record a backup video of a good run
- [ ] Voice: Edge Impulse model not started (recordings of robot, object names, stop). Typed words work as a fallback

## 8. Saving and paperwork

- [ ] Commit the Dec 8-9 work (pinout, software PWM, servo output, 2-DOF arm, camera window, calibration median, test
      scripts, overlay, docs). `best.pt` is git-ignored; `scripts/vision_cal.json` is not: decide whether to commit
      it (it changes with each camera) or add it to `.gitignore`
- [ ] Rewrite `docs/HARDWARE_SETUP.pdf` for the new pinout (it still shows a PCA9685)
- [ ] Update the proposal and parts list: Jetson, TB6612, tracked base, 3 servos on direct PWM, USB / Pi camera
- [ ] Report: DOF table, sim results, hardware findings
