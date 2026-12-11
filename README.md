# Voice-controlled pick-and-place robot

Embedded systems final project. On a wake word plus an object name ("robot, cube"), a tracked robot
searches with its camera, drives to the object, lines up and picks it up with a grip chosen for its shape
(ball, cube, cylinder, or the lab parts: servo, DC motor, ultrasonic sensor).

Hardware: Jetson Orin Nano (main computer), tracked chassis with 2 TT motors on a TB6612 driver, a 2-DOF arm
(16 cm link on a shoulder servo, wrist roll servo) and a claw servo, all three servos on the Jetson's PWM pins.

Jetson header pins (since Dec 8): shoulder 15, wrist roll 32, claw 33 (hardware PWM, 200 Hz); track speed 16 / 18
(software PWM), track direction 29 / 31, STBY 7; MPU-6050 on I2C 3 / 5 (not used by the code).

What's left before the demo: [docs/TODO.md](docs/TODO.md). Original plan, measurements and open decisions: [docs/PLAN.md](docs/PLAN.md).

## Files

`scripts/` is the robot code (runs on the Jetson). `simulations/` tests that same code on a laptop.

| File | Runs on | What it does |
|---|---|---|
| `scripts/drive.py` | Jetson | Track motors: pin mapping, speed limit, STBY hardware stop. `python3 drive.py` = motor test |
| `scripts/arrows.py` | Jetson | Minimal drive test over SSH: arrow keys drive the tracks while held, space stops, + / − speed, q quits |
| `scripts/shoulder.py` | Jetson | Interactive shoulder control: type an angle (-90 up, 0 level, 30 down), `u<us>` for a raw pulse, `+`/`-` to step; ramps each move and holds |
| `scripts/mpu6050.py` | Jetson | MPU-6050 check on I2C bus 7 (`--bus`, `--addr`): WHO_AM_I, then live accel, gyro, roll / pitch, temperature |
| `scripts/servo15.py` | Jetson | One servo on one PWM pin: `servo15.py` (pin 15), `--pin 32` / `--pin 33`, `claw` (open, close 30 deg, open), or a pulse in us to hold, for finding calibration values |
| `scripts/armkeys.py` | Jetson | Arm test over SSH: arrows move shoulder / wrist roll, o / c the claw, 1-6 run a full pick, x goes limp; shows each joint's angle and pulse for setting `CAL` |
| `scripts/keydrive.py` | Jetson | Autonomy in a terminal with keyboard override: 1 2 3 find and pick ball / cube / cylinder, arrows take over while held, space stops, r releases |
| `hardware/motor_drv8833.dts`, `hardware/install_motor_overlay.sh` | Jetson | Device-tree overlay: pins 15/32/33 as PWM for the servos, 16/18/29/31/7 as GPIO for the track driver; the script compiles it, installs it in `/boot` and swaps it into `extlinux.conf` (run with sudo, reboot) |
| `scripts/gui.py` | Jetson | Manual control panel (tkinter): drive with W/A/S/D, shoulder, wrist roll and claw sliders, Stow / Pick buttons, live camera with detections, e-stop. `python3 scripts/gui.py` |
| `scripts/console.py` | Jetson | `gui.py` plus a Mission box: choose the part, Start, and it spins on the spot until it sees the part (untick to stand still), approaches and picks. Sliders stay live during a pick: dragging one takes that joint over, the pick goes on with the rest. `python3 scripts/console.py --camera 0 [--model parts.pt] [--cam-x 10]` |
| `scripts/gyro.py` | Jetson | MPU-6050 heading (z gyro) that keeps the blind creep straight in console.py and main.py. `python3 scripts/gyro.py` prints the heading live (left = +) |
| `training/merge.py`, `training/train.py` | laptop / Colab | Merge YOLO-format datasets by class name (Trainable IoT + DC Motor + your own photos), fine-tune YOLOv8n; `scripts/vision.py --model best.pt` then detects with it |
| `scripts/arm.py` | Jetson | DOF of the system, arm geometry (2 DOF: shoulder swing + wrist roll), gripper grips indexed by shape, servo driver. `python3 arm.py` prints the DOF table, `arm.py test` moves each servo in turn |
| `scripts/robot.py` | Jetson | Task logic: voice words → search → approach → park → settle → done |
| `scripts/vision.py` | Jetson | Camera detector: finds objects of any colour on a plain floor and names them by silhouette (ball round, cube square, cylinder tall); size at 30 cm gives distance; returns bearing and distance |
| `scripts/main.py` | Jetson | The robot: voice (or typed words) → camera → task logic → tracks, then the arm picks |
| `simulations/sim.py` | laptop | 2D top-down sim of search and driving |
| `simulations/arm_sim.py` | laptop | MuJoCo grasp sim with the base parked; sweeps claw closure per shape |
| `simulations/mission_sim.py` | laptop | MuJoCo full mission: search, drive, park, pick; saves a video |
| `test_robot.py` | laptop | All checks: pin logic, voice parsing, DOF limits, grasps, full missions |
| `simulations/cad/` | — | Chassis meshes for the MuJoCo sims (see credits) |

The robot code falls back to fake GPIO / PWM off the Jetson, so everything runs on a laptop.
The sims run the same `robot.py`, `drive.py` and `arm.py` code as the robot.

## Run

```sh
pip install -r requirements.txt
python3 test_robot.py                          # all checks
python3 scripts/vision.py calibrate floor      # bare floor in view, once; then:
python3 scripts/vision.py calibrate ball       # object centred 30 cm away, once per object
python3 scripts/main.py                        # run the robot; type the words until the voice model exists
python3 scripts/main.py --voice model.eim      # with the Edge Impulse keyword model
~/envs/robot/bin/python scripts/vision.py --model best.pt   # YOLO on the Jetson: needs the ~/envs/robot venv (CUDA torch)
python3 scripts/arm.py                         # DOF table and per-shape grips
python3 scripts/drive.py                       # motor test (on the Jetson; prints pin writes elsewhere)
sudo hardware/install_motor_overlay.sh         # once per Jetson: PWM pinmux for the tracks, then reboot
python3 scripts/arrows.py                      # drive the tracks with the arrow keys (works over SSH)
python3 scripts/arm.py test                    # servo test: claw, wrist roll, shoulder in turn, slowly
python3 scripts/armkeys.py                     # move each arm joint from the keyboard (works over SSH)
python3 scripts/keydrive.py --camera csi       # autonomy plus arrow-key override in a terminal
python3 simulations/sim.py --trials 200        # 2D: search and parking success rate
python3 simulations/arm_sim.py                 # MuJoCo: grasp sweep, saves outputs/arm_sim.png
python3 simulations/mission_sim.py cube        # MuJoCo: full mission, saves outputs/mission_cube.mp4
mjpython simulations/mission_sim.py cube --view   # watch live (macOS needs mjpython for the viewer)
```

## Status

- Arm lengths, servo calibration and object sizes are estimates. Measure the real arm, update the
  constants at the top of `scripts/arm.py`, then re-run `simulations/arm_sim.py` and `test_robot.py`.
- In simulation, the ball needs the arm within about ±5 mm of the right distance, so the camera's
  distance estimate at ~20 cm matters most.
- Treads aren't simulated: the base moves at the speed the tracks command.

## Credits

Chassis meshes in `simulations/cad/` are from "Tank Prototype v1" by philipp14
(https://www.thingiverse.com/thing:3612650), a remix of "ProtoTank" by timmiclark,
licensed under Creative Commons Attribution. Converted to binary STL; unused parts omitted.
