# Voice-controlled pick-and-place robot

Embedded systems final project. On a wake word plus an object name ("robot, cube"), a tracked robot
searches with its camera, drives to the object, lines up and picks it up with a grip chosen for its shape
(ball, cube, cylinder, or the lab parts: servo, DC motor, ultrasonic sensor).

Hardware: Jetson (main computer), tracked chassis with 2 TT motors on a DRV8833-style driver,
arm of one 16 cm link on a shoulder servo plus a claw servo on a PCA9685 PWM board.

Status, Monday bring-up checklist and open decisions: [docs/PLAN.md](docs/PLAN.md).

## Files

`scripts/` is the robot code (runs on the Jetson). `simulations/` tests that same code on a laptop.

| File | Runs on | What it does |
|---|---|---|
| `scripts/drive.py` | Jetson | Track motors: pin mapping, speed limit, STBY hardware stop. `python3 drive.py` = motor test |
| `scripts/gui.py` | Jetson | Manual control panel (tkinter): drive with W/A/S/D, arm and claw sliders, Stow / Pick buttons, live camera with detections, e-stop. `python3 scripts/gui.py` |
| `training/merge.py`, `training/train.py` | laptop / Colab | Merge YOLO-format datasets by class name (Trainable IoT + DC Motor + your own photos), fine-tune YOLOv8n; `scripts/vision.py --model best.pt` then detects with it |
| `scripts/arm.py` | Jetson | DOF of the system, arm geometry (one-link shoulder swing), gripper grips indexed by shape, servo driver. `python3 arm.py` prints the DOF table |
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
python3 scripts/arm.py                         # DOF table and per-shape grips
python3 scripts/drive.py                       # motor test (on the Jetson; prints pin writes elsewhere)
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
