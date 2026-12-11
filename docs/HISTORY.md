# Project history: the old CLAUDE.md, up to Dec 11, 2026

Day-by-day notes. Parts are outdated or contradict each other (newer lines override older). `CLAUDE.md` has the current state.

# Voice-controlled pick-and-place robot (embedded systems final project)

Read `docs/TODO.md` first: what's left before the demo, in priority order (kept current; tick items as they're done).
`docs/PLAN.md`: original schedule, values still to measure, sim findings, open decisions.
`README.md` lists every file and how to run it.

## Situation
- Software was finished over the weekend of Dec 5–6, 2026. Mon–Wed Dec 7–9: assembly, wiring, calibration and real runs.
  Thu Dec 10: demo and presentation. Work now is hardware bring-up and tuning, not new features.
- Hardware: Jetson Orin Nano Developer Kit (confirmed Dec 8), tracked chassis with 2 TT motors on a TB6612 driver (pins in `scripts/drive.py`),
  3 servos straight on the Jetson's PWM pins (no PCA9685 on the robot; `arm.JetsonServos`). The arm is 2 DOF: shoulder pitch (servo 1, a rigid 17 cm link (shaft centre to fingertips)) and wrist roll (servo 2, turns the claw about the arm,
  360 deg, held at `arm.ROLL_HOLD` during picks); claw on servo 3. USB or CSI camera. MPU-6050 on I2C bus 7 (0x68), unused.
- Professor's two explicit asks: a gripper driver indexed by shape (`arm.GRIPS`, `Arm.pick`) and the system's DOF defined
  (`arm.DOF`, printed by `python3 scripts/arm.py`). Not reinforcement learning.

## What exists (as of Dec 9)
- Objects: ball, cube, cylinder, plus the lab parts servo (SG90), motor (TT gear motor), sensor (HC-SR04), all with grips in `arm.GRIPS`,
  sized in `arm_sim.SHAPES` (standard sizes, not measured) and picked in sim. Jumper wires are recognise-only: too thin for the claw
  (lowest grip is about 1.55 cm, the +30 deg shoulder limit). `robot.OBJECTS` follows `arm.GRIPS`.
- Dec 9 demo objects (`objects.txt`): targets sensor, lcd, matrix (grips tuned in mission sims: lcd 10/10, matrix 9/10;
  both must lie square to the robot, LCD long side pointing at it, since the claw opens only ~4 cm), later motor and
  joystick (need robot-camera photos + retrain). Recognise-only: breadboard, button, led, number led (no closure
  holds it in sim), remote, resistor, jumper. Target names are one word (commands split on spaces). Measured Dec 9:
  claw opens ~4 cm; fingertips touch the floor at the +30 deg shoulder limit with the claw servo on top (ROLL_HOLD 0 =
  1500 us), so SHOULDER_H is 8.5 cm (ARM_LEN 17 cm, shaft centre to fingertips, measured Dec 10) and the lowest grip ~1.05 cm. Servo aim re-tuned to -20 mm after that change.
  DC-Motor is off in `vision.RUNTIME` (its class came from 26 photos of a different motor and fires on the HC-SR04).
- Servo calibration after the Dec 10 remount (`arm.CAL`): shoulder level = 1100 us, reach -54 deg (500 us, servo end) to
  +30 deg (fingertips on the floor, 1433 us); wrist turns only ~213 deg over 500-2500 us: roll 0 (ROLL_HOLD) = claw servo up
  = 767 us for picks, 185 (ROLL_DRIVE) = servo down = 2500 us for driving (an up servo blocks the camera); claw open 722 us,
  closed (70) 1500 us. Default = `Arm.park()` (REST, servo down, claw closed); `pick` turns the wrist up first (1 s);
  `release` opens the claw with the servo up, then parks. Servos: connect the battery before starting any script.
  Stow (`arm.REST`) is now 18 deg below level (1300 us): an arm pointing up blocks the camera. `scripts/gui.py` has a
  slider per joint and track, a raw-pulse slider per servo and Send defaults / Limp. Wrist flipped under the claw during
  a pick on Dec 9 (claw servo on top is top-heavy): check it holds now; slow the swing or power the servos separately if not.
- Vision: default is shape-on-floor (`vision.py calibrate floor`, then `calibrate <name>`; any object colour). `--model best.pt` uses
  YOLOv8n instead (no floor calibration); `vision.RUNTIME` maps YOLO classes (Wire, Servo_Engine, DC-Motor, Ultrasonic_Sensor) to
  robot names. Detection must be calibrated per part at 30 cm on the mounted camera.
  On the Jetson, YOLO runs only under `~/envs/robot/bin/python` (venv with system packages; CUDA torch 2.15 copied from
  `~/vla_env` as in `~/setup_vla_env.sh`, ultralytics with torch/numpy pinned, pip OpenCV removed so the GStreamer one is used).
  GPU: about 21 ms/frame. `best.pt` lives in the repo root (copied from the Mac).
  System `python3` has no torch; it still runs everything else, including `test_robot.py`.
- Status Dec 9 (night): every link ran on the Jetson. Tracks drove on the old pins (32/33), not yet on 16/18 (tracks not
  fitted). Shoulder moves on 15, claw on 33 (wrist on 32 untested). USB camera + YOLO detect on the GPU. Bench run of
  `main.py` (target `motor`, motor slid toward the lens by hand, since the base can't move yet) went SEARCH → APPROACH →
  SETTLE → DONE → "picking motor at 21.0 cm", but the servos made no sound: open issue #1 in `docs/TODO.md`.
- `main.py` opens a camera window when there's a display (`--no-view` turns it off): detections in green, the chased
  target in yellow, state and target distance / bearing from the chassis centre. Words are typed in the terminal.
- Calibration (`vision.py calibrate <part>`): object exactly 30 cm (`CAL_DIST`) from the lens, green box with the right
  name, then SPACE (q only quits). Saves the median box height of 15 frames to `scripts/vision_cal.json` (committed;
  redo per camera). Motor stop distance is 21.8 cm from the chassis centre = about 12 cm from the lens with `CAM_X` 0.10.
- Detection weaknesses: the model confuses the HC-SR04's back with the motor and the motor with the sensor; motor
  detection flickers beyond ~40 cm. Fix planned: retrain with robot-camera photos (`docs/TODO.md` section 5).
- Camera: Raspberry Pi camera v2 (IMX219, CSI), the default in every script since Dec 9 (`--camera 0` would pick a USB
  camera; the USB ZEB-PURE PLUS is retired). It shows up as /dev/video0 but gives raw Bayer there (green picture):
  always open it through GStreamer (`vision.open_camera("csi")`). It is plugged into CAM0 = IMX219 port A: the boot overlay
  must be `tegra234-p3767-camera-p3768-imx219-A.dtbo` (the Dual overlay, left from a stereo setup, makes Argus fail with
  "FrameConsumer" errors when one camera is fitted; old line saved in /boot/extlinux/extlinux.conf.bak-dualcam). Mounted
  upside down, so the pipeline uses `nvvidconv flip-method=2`. Argus fails ("Failed to create FrameConsumer") whenever
  $DISPLAY is set on this Jetson's X desktop, so `open_camera` hides DISPLAY while it opens the camera (test by hand:
  `env -u DISPLAY gst-launch-1.0 nvarguscamerasrc num-buffers=30 ! fakesink`). /dev/video10 is a v4l2loopback, not a camera. JetPack's
  nvarguscamerasrc and the IMX219 overlay are in place (v2 works; HQ / IMX477 needs the overlay swapped; v3 / IMX708 unsupported).
- Power: "system throttled due to overcurrent" pop-ups (oc3 counter in /sys/class/hwmon/hwmon4). Jetson runs from its
  adapter in 15 W mode; suspect servos on the Jetson's 5 V pin, unconfirmed.
- `scripts/gui.py`: manual drive/arm/camera panel. Over SSH without a display: `scripts/arrows.py` (tracks only)
  and `scripts/keydrive.py` (autonomy with arrow-key override).
- Pins (Dec 9): shoulder servo 15, wrist roll servo 32, claw servo 33 (hardware PWM, 200 Hz; shoulder moved off 33 on Dec 9,
  it wouldn't move there, only on 15; the claw does work on 33, so most likely the shoulder's old jumper); track speed AIN1/BIN1 on 16/18 (software PWM), direction 29/31, STBY 7. The Orin Nano header has only 3 hardware PWM pins (15, 32, 33)
  and none of them goes below ~195 Hz, so servos get 200 Hz pulses (`arm.SERVO_HZ`) and the tracks use `drive.SoftPWM`.
  Pinmux: `hardware/motor_drv8833.dts`, installed by `sudo hardware/install_motor_overlay.sh` + reboot (not `jetson-io.py`).
  Never `GPIO.setup()` a pin before `GPIO.PWM()` on it (Jetson.GPIO then closes a shared fd → EBADF in `cleanup()`).
  `scripts/servo15.py` tests one servo on pin 15 (or `--pin 32` / `--pin 33`).
- `training/`: `merge.py` (Roboflow YOLO exports + `"my_photos:5"` repeats), `train.py`, `gpu_job.sh` (PBS job on the university cluster:
  `ssh hpc`, project in `~/emb_yolo`, venv `~/envs/yolo`, queue `gpu`). First model trained (mAP50 0.93 on bench photos).
  `best.pt`, datasets and runs are git-ignored. Next accuracy step: 40-60 photos per part from the robot's own camera, retrain.
- Not built: placing. After a pick the robot just holds the object (`release` drops it where it is). Idea in `docs/PLAN.md` (Open
  decisions): carry it to a printed ArUco sign, lower it and let go.
- `docs/HARDWARE_SETUP.pdf`: how to connect the Jetson, base, arm and camera to the code (outdated: pre-Dec 8 pinout with a
  PCA9685; the pins above are current). `diagram.png`: the runtime flow.
- Sim videos named `*_1dof` are the current one-link arm (wrist roll isn't simulated: picks hold it fixed); unsuffixed `mission_*` / `arm_sim.png` are the old two-link arm (kept).

## Handoff, Dec 10 morning (newest; overrides anything older above)
- User reports all hardware works. Open work: object detection + distance calibration for sensor, motor, lcd, joystick.
  Training runs on the university GPU from the Mac (user's choice), not Roboflow and not the Jetson.
- Wrist: roll 0 = claw servo up = 767 us, slider range 0..185; 185 (2500 us) is the servo's limit and was still short of
  straight down. Proposed fix: refit the claw one spline tooth toward "down", then re-set `CAL` / `DOF` / `ROLL_DRIVE`
  from the raw pulses (raw up ~900 expected). Not known whether it was done.
- Camera looks too close to level: estimated nearest visible floor ~20 cm, but the robot parks ~12 cm from the lens, so it
  probably loses the part before parking. User told to tilt it down BEFORE calibrating / taking photos (not confirmed done).
- New, tested only on fake photos / in sim (real photos, cluster job and ground calibration not run yet):
  - `scripts/vision.py calibrate ground`: click the floor at 12-60 cm from the lens; saves camera height + tilt in
    `vision_cal.json`. With `--model`, distance then comes from the box's bottom edge for every part, no per-part 30 cm
    calibration. Redo if the camera moves. `vision.HALF` = near edge to middle of each part.
  - `scripts/teach.py <part>` (B = bare floor, SPACE = save, A = auto, U = undo): photos boxed automatically by difference
    from the bare floor, into `robot_photos/teach/` (git-ignored). `other` = things to ignore. ~40 per part.
  - `training/train_parts.py` -> `parts.pt` (fine-tunes `best.pt`); cluster job `training/gpu_parts.sh`, run in `~/emb_yolo`.
  - `joystick` added to `arm.GRIPS` and the sims (10/10 in sim, size guessed: measure the real one).
- Moving: on the Jetson `tar czf ~/parts.tgz best.pt robot_photos/teach training/train_parts.py training/gpu_parts.sh`;
  Mac: scp to `hpc:emb_yolo/`, untar, `qsub training/gpu_parts.sh`, log `live_parts.log`; copy `parts.pt` back to the Jetson
  repo root. Run: `~/envs/robot/bin/python scripts/main.py --model parts.pt`, type `robot sensor`.
- `motor` = TT and stepper as one class, but the grip is tuned for the TT only.
- Dec 10 (later): the USB ZEB-PURE PLUS camera is back, on the front of the claw (Pi camera not detected; ribbon
  unplugged?). Run every script with `--camera 0`. Picture is upright as is (no flip). The camera now moves with the
  arm: ground calibration, teach photos and detection are only valid in the drive pose (REST + ROLL_DRIVE). Check
  flip-method in that pose, re-measure `main.CAM_X` (lens ahead of chassis centre at REST, pass `--cam-x`).
  The view is lost once `pick` turns the wrist.
- `scripts/console.py` (Dec 11): gui.py + Start/Stop mission (robot.Brain, as main.py; stands still while searching
  unless 'spin to search' is ticked: parts are kept in front of the robot). Arm sliders stay live during picks via
  `console.Guard` (a dragged joint is the user's until the next arm routine). Plan: parts only in front of the robot.
- Dec 11: `arm.ROLL_DRIVE` = `ROLL_HOLD` (0 deg, 767 us): drives at the pick angle since the camera is on the claw
  (was 185 = 2500 us). Overrides the ROLL_DRIVE values above.
- Dec 11: ground calibration redone from the sensor's YOLO box at 15/20/30 cm (h 9.4 cm, tilt 16.4 deg, 1.4 px);
  not detected at 40 cm with best.pt. `main.CAM_X` = 0.235 (lens 23-24 cm ahead of the chassis centre).
  `robot.LOOK` = 0.40 so the part is still in view when the blind finish starts (parking is ~22.7 cm = under the lens).
- `main.CAM_Y` = 0.03 = lens 3 cm left of the claw centre (measured); SETTLE re-aims if the still reading is > 2x BLIND_ALIGN off (camera on the claw's left side; 7 cm pushed the part off the image edge).
  console: approach commands scaled up to at least MIN_MOVE 0.42 (0.27 stalled the tracks); log in simulations/outputs/console_log.csv. Console has a live
  'aim trim' slider and 'mission speed' (x APPROACH commands, default 1.8). robot.Brain backs up if it loses the part
  within NEAR_LOST of its stop (overshoot).
- `drive_cal.json` speed 0.15 -> 0.19 m/s (Dec 11): runs landed 5 cm past (at 0.15) and 2 cm short (at 0.201): +-2 cm is the
  run-to-run spread. `robot.BLIND_EXTRA` 2 cm added to every blind drive (two runs in a row 2 cm short). A false 'sensor' ~14 cm from the lens, -12 deg, shows on the first frame of most runs (CONF 0.25).

## Rules for this repo
- `scripts/` is the robot code; `simulations/` runs that same code. One source of truth: arm geometry, limits and grips live
  only in `scripts/arm.py`; the sims import them.
- Run `python3 test_robot.py` after any change (about a minute). It checks pins, voice parsing, DOF limits, vision, grasps and
  full MuJoCo missions.
- After changing arm measurements: update `scripts/arm.py`, run `python3 simulations/arm_sim.py`, then `test_robot.py`.
- Sim outputs go to `simulations/outputs/` (git-ignored). Downloads and photos in the repo root are git-ignored on
  purpose; the handoff PDF is committed under `docs/` (its ignore rule was turned off on Dec 8).
- If `docs/PLAN.md` changes, regenerate `docs/PLAN.pdf` (Markdown → HTML → headless Chrome print).
- Never commit or push without the user saying so.
- Treat the user's name, email and project details as private; don't put them in requests to outside services.
- macOS: no `sed -i` without `''`, no `timeout`; use `python3 -m pip`. Use Python for multi-line file edits.
- Dec 11 (late): lab parts dropped for the demo (picks kept failing). `parts.pt` (repo root, trained on the Mac) detects
  duck, bulbasaur, charizard (classes 0-2). Mapped in `vision.RUNTIME`; grips in `arm.GRIPS`, `vision.HALF`,
  `arm_sim.SHAPES` and `mission_sim.LAYOUT` use GUESSED sizes (30x30x40 mm): measure and update. The Mac's copy of
  vision.py (repo root) only differed in RUNTIME + CONF 0.4; merged into scripts/vision.py, CONF kept at 0.25.
  Run: `~/envs/robot/bin/python scripts/console.py --camera 0 --model parts.pt`. Ground cal is from the sensor and still valid.
  The .git folder is corrupt (empty object 12/3230..., "bad object HEAD"): fix before any commit.
- Dec 11: duck aim check (duck on the claw's centre line at 15/23/34 cm from the lens): 2.8/4.0/3.1 cm right of the
  lens = CAM_Y 3 cm confirmed, no camera yaw. A perfectly aimed run (0.3 deg) still missed right: the blind creep
  curves right. `robot.BLIND_TRIM` (0.06: left x0.94, right x1.06), applied only in console.py/main.py (not the sims);
  live 'creep balance' slider in the console. SETTLE re-aim threshold now 1.5x BLIND_ALIGN (2.6 deg).
- Dec 11: blind creep now holds its heading with the MPU-6050 (`scripts/gyro.py`, z gyro, left = +). Measured with
  0.5/0.5 open loop: 13.4 deg right in 1.8 s; with trim 0.12 (`robot.BLIND_TRIM`, the console's 'creep balance')
  + 0.05 per deg of heading error (`gyro.HOLD_K`): -1.7 deg. Applied in console.drive_tick (20 Hz) and main.py, never
  in the sims. Gyro is reset when the claw lifts (robot still, aimed). Without a gyro the fixed trim alone is used.
- Dec 11 (duck measured by the user: base 3 cm, head 1-1.5 cm, 3.5 cm tall): a 3 cm body in the 4 cm claw leaves
  5 mm a side, less than the aim error SETTLE accepts (2.6 deg at 37 cm = 1.7 cm). Duck grip moved to the HEAD
  (`arm.GRIPS` height 2.75 cm, close 65; sim stand-in = 13 mm wide box): duck must face the robot. The gyro creep now
  steers to the settled bearing (`Brain.aim` -> `Gyro.reset(target)`). Console log has gyro_deg + real track commands.
  Bulbasaur / charizard sizes still guessed. Not yet confirmed on the real robot.
- Dec 11: duck run with the head grip: creep straight (gyro 0.8 deg at the end), fingers just touched the head, short.
  Console now sets `robot.BLIND_EXTRA` to `console.REACH_EXTRA` 3.5 cm (was 2) with a live 'creep extra' slider.
- Dec 11 (root cause of the day's overshoot / hunting, seen once the gyro was logged): camera frames were ~0.4 s old
  (OpenCV queue, loop ~9 Hz) and the tracks pull right. Fixes: `vision.Latest` (USB camera thread, newest frame only);
  console APPROACH is steered by the gyro (`console.gyro_steer`: goal = heading at the frame + chassis bearing; spot
  turns at SPIN_CMD with SPIN_START/SPIN_STOP, driving turns GYRO_KT + BLIND_TRIM x fwd); Brain leaves SETTLE for
  APPROACH after LOST_LIMIT steps without the part. Tests pass; NOT yet run on the robot (console was open).
- Dec 11: gyro zero taken at console start was wrong once (heading ran at -10 deg/s; creep steered hard left and
  missed). `Gyro.park(still)` (called from console.drive_tick / main) now re-zeroes the bias whenever the tracks are
  commanded still for 0.6 s and the raw rate is steady (STILL_SPREAD). Log has gyro_bias.
- Dec 11: clean duck run after the gyro re-zero (approach smooth, settle 1.8 deg left, creep straight) but the creep
  only reached 0.3 of the 1.8 deg aim: `gyro.HOLD_KI` added (PI), HOLD_MAX 0.4. Console retry (user's ask): after a
  mission pick it backs up RETREAT_S (gyro hold), lowers the closed claw to REST and looks LOOK_FRAMES frames; target
  still on the floor in >= LOOK_HITS = missed -> `start(retry=True)`, up to RETRIES 3 (log lines start with '#').
  Servos give no feedback, so the camera decides. Compiles + tests pass; NOT yet run on the robot.
- Dec 11, ~09:45: FIRST REAL PICKS. User: "last two runs were perfect" (duck, head grip, facing the robot, console.py
  with parts.pt, defaults: aim trim 3 cm, creep balance 12 %, creep extra 3.5 cm, unless the user moved a slider).
  Working chain: vision.Latest (fresh frames) -> gyro-steered APPROACH -> SETTLE -> lift -> gyro PI creep to the
  settled aim -> pick -> back up + camera check (+ retry). Don't retune this without a failing log.
  Still open: bulbasaur / charizard grips use guessed sizes; .git is corrupt; main.py has the creep hold but not the
  gyro-steered approach, check or retry (use console.py for the demo).
  (Those two perfect runs were on the console started BEFORE the last check change: check = det.find + 17 cm retreat.
  The newer check (any sighting, 25 cm retreat) is untested: watch for a false retry while holding the duck.)
- Dec 11 09:42 run (after the two perfect ones; old check): duck lost in SETTLE -> backed up -> found (recovery works);
  creep swung 1.6 deg LEFT of a -0.6 deg aim, ended 1.5 deg off: the tracks' pull varies run to run. For the next
  console start: gyro.HOLD_K 0.10, HOLD_KI 0.3, robot.BLIND_TRIM 0.08 (untested). Each run's log is now kept
  (console_log_<MMDD_HHMMSS>.csv next to console_log.csv).
- The 09:42 run also PICKED (3 in a row). Creep tuning put back to the proven values (HOLD_K 0.05, HOLD_KI 0.2,
  BLIND_TRIM 0.12); the stiffer values in the line above were never run and are gone.
- Dec 11: release = open the claw at REST (`Arm.drop`), back `main.RELEASE_BACK` 5 cm (so the closing claw doesn't
  grab the part again), then the default pose. Console: Release button -> drop -> check phase "release" (reverse with
  gyro hold in drive_tick) -> park. main.py: `claw.release(back)`. gui.py alone still doesn't back up. Untested on the robot.
