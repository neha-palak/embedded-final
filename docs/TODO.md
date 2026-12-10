# Remaining work

As of Dec 10, 2026 (demo day). Details of everything below are in `CLAUDE.md`.

Current pins: shoulder servo 15, wrist roll servo 32, claw servo 33 (hardware PWM, 200 Hz); track speed 16 / 18
(software PWM), direction 29 / 31, STBY 7. YOLO runs only under `~/envs/robot/bin/python`.
Manual control: `~/envs/robot/bin/python scripts/gui.py --model best.pt` (slider per joint and track, raw pulse
sliders 400-2600 us, Default / Release / Limp / Pick buttons, camera view). Only one program can use the camera and
the servo pins at a time: close the panel before `main.py`, `vision.py`, `servo15.py`, `capture.py`.

## 1. Servos not moving (top priority, Dec 10)

With the panel open, the Jetson sends the right pulses (checked in /sys/class/pwm: shoulder 1133, wrist 2500,
claw 966 us), but no servo moves. So it's power or ground, not code. The overcurrent counter
(`/sys/class/hwmon/hwmon4/oc3_event_cnt`) jumped from 38 (Dec 9) to 25065.

- [ ] Battery connected, switched on, charged (2S above ~7 V); 5-6 V regulator in and out wired
- [ ] Every servo's red wire on the battery / regulator, never a Jetson pin; supply minus joined to a Jetson GND
- [ ] Servo plugs on the supply rail still seated after the Dec 10 remount
- [ ] Then panel → Default: arm at rest, claw servo down, claw closed
- [ ] Rule: connect the battery before starting any script, close the script before disconnecting; don't turn joints
      by hand unpowered (servos snap back on power-up)

## 2. Arm: real picks (calibration done Dec 10)

Calibrated to the remounted arm (`arm.CAL`, `arm.SPAN`, `arm.REST`, `arm.ROLL_HOLD`, `arm.ROLL_DRIVE`): shoulder level
1100 us, rest 18 deg down (1300), fingertips on the floor at +30 (1433); wrist servo up 767 us (picks), down 2500 us
(driving; the wrist only turns ~213 deg); claw open 722, closed 1500. ARM_LEN 17 cm, SHOULDER_H 8.5 cm.
Sequences: Default = park (servo down, claw closed); Pick turns the wrist up first (1 s); Release opens with the servo
up, then parks. All sim-tested and traced on a fake board, NOT yet seen on the real arm.

- [x] Wrist roll on pin 32 tested; claw, shoulder, wrist calibrated; arm length and pivot height measured
- [ ] Real pick, sensor: panel → Release, shoulder slider 27, sensor centred under the open fingers then 1.5 cm further
      out, Default, Pick sensor. Watch: wrist stays servo-up on the way down (it flipped once on Dec 9: top-heavy),
      fingers close around it, it holds. If it lands short / long, adjust `GRIPS["sensor"]["aim"]`
- [ ] Same for lcd (shoulder 30, long side pointing at the robot, 1.5 cm further) and matrix (30, square, 2 cm)
- [ ] Arm length 17 cm was read across the floor at the rest pose; along the arm it may be ~18 cm. Measure shaft centre
      to closed fingertips along the arm; if 18, set `ARM_LEN` 0.18 and `SHOULDER_H` 0.09, rerun sims and tests

## 3. Demo objects (objects.txt)

Targets (grips in `arm.GRIPS`): sensor; lcd and matrix (must lie square to the robot, the claw opens only ~4 cm);
later motor and joystick. Recognise-only (`vision.RUNTIME`): breadboard, button, led, number led (no grip holds it in
sim), remote, resistor, jumper. Target names are one word (commands split on spaces).

## 4. Camera (done Dec 9-10)

- [x] Pi camera v2 on CAM0 = port A, boot overlay `imx219-A` (the Dual overlay broke it); `DISPLAY` hidden while
      opening (Argus EGL bug); flipped 180 deg (mounted upside down); default in every script
- [x] Tilted down; arm rests low with the claw servo down so it stays out of view
- [ ] Measure the lens position ahead of the chassis centre (and sideways if off-centre), set `CAM_X` in `main.py`
- [ ] Recalibrate each target at 30 cm: `~/envs/robot/bin/python scripts/vision.py calibrate <part> --model best.pt`

## 5. Detection quality (retrain, on the Mac + cluster)

The current model finds the sensor only when it's large in the picture (close up); at 30-45 cm on the floor it misses
it, and it calls the PC case "LCD". `DC-Motor` is switched off (26 photos of a different motor; fired on the HC-SR04).
Joystick isn't a class yet.

- [ ] Photos with the robot camera at the final tilt, arm at Default: `python3 scripts/capture.py <name>` (SPACE saves,
      q quits; into `robot_photos/<name>/`, git-ignored). About 50 each of sensor, lcd, matrix, motor (TT and stepper),
      joystick at 15-60 cm, plus `both` (several parts), `kit` (other objects), `empty` (floor and claw only)
- [ ] Copy `robot_photos/` to the Mac; label in Roboflow with the training class names (Ultrasonic_Sensor, LCD,
      LED_Matrix, DC-Motor, a new Joystick, ...); export YOLOv8
- [ ] On the Mac: `python3 training/merge.py "Trainable_IoT_Dataset/Trainable IoT-3" "<export>:5"` (leave out the old
      "DC Motor" set), train on the cluster (`training/gpu_job.sh`), copy `best.pt` to the Jetson (keep the old one as
      `best_old.pt`), re-enable `"DC-Motor": "motor"` and add joystick in `vision.RUNTIME`, grips for motor and joystick

## 6. Tracks

- [ ] Fit the tracks; robot lifted, panel's track sliders or `python3 scripts/drive.py`: first test of pins 16 / 18

## 7. Full runs (before the demo)

- [ ] Floor runs with `main.py` from a few starting spots, for each target
- [ ] Record a backup video of a good run
- [ ] Voice: typed words work; Edge Impulse model not started

## 8. Saving and paperwork

- [ ] Commit the Dec 9-10 work (camera, objects, arm calibration, grips, panel, capture.py, docs): nothing committed yet
- [ ] Rewrite `docs/HARDWARE_SETUP.pdf` for the new pinout (it still shows a PCA9685)
- [ ] Report: DOF table (`python3 scripts/arm.py`; wrist range now measured), sim results, hardware findings
