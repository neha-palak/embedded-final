# Voice-controlled pick-and-place robot (embedded systems final project)

Read `docs/PLAN.md` first: status, Monday–Thursday schedule, values still to measure, sim findings, open decisions.
`README.md` lists every file and how to run it.

## Situation
- Software was finished over the weekend of Dec 5–6, 2026. Mon–Wed Dec 7–9: assembly, wiring, calibration and real runs.
  Thu Dec 10: demo and presentation. Work now is hardware bring-up and tuning, not new features.
- Hardware: Jetson (Orin Nano assumed), tracked chassis with 2 TT motors on a DRV8833-style driver (pins in `scripts/drive.py`),
  3 servos on a PCA9685 (shoulder = the only arm joint, a rigid 16 cm link; claw on servo 3; servo 2 rolls the claw and is unused) over I2C (assumed, not yet confirmed), USB or CSI camera.
- Professor's two explicit asks: a gripper driver indexed by shape (`arm.GRIPS`, `Arm.pick`) and the system's DOF defined
  (`arm.DOF`, printed by `python3 scripts/arm.py`). Not reinforcement learning.

## What exists (as of Dec 7)
- Objects: ball, cube, cylinder, plus the lab parts servo (SG90), motor (TT gear motor), sensor (HC-SR04), all with grips in `arm.GRIPS`,
  sized in `arm_sim.SHAPES` (standard sizes, not measured) and picked in sim. Jumper wires are recognise-only: too thin for the claw
  (lowest grip is about 1.55 cm, the +30 deg shoulder limit). `robot.OBJECTS` follows `arm.GRIPS`.
- Vision: default is shape-on-floor (`vision.py calibrate floor`, then `calibrate <name>`; any object colour). `--model best.pt` uses
  YOLOv8n instead (no floor calibration); `vision.RUNTIME` maps YOLO classes (Wire, Servo_Engine, DC-Motor, Ultrasonic_Sensor) to
  robot names. Detection must be calibrated per part at 30 cm on the mounted camera.
- `scripts/gui.py`: manual drive/arm/camera panel; the first thing to run on the real robot.
- `training/`: `merge.py` (Roboflow YOLO exports + `"my_photos:5"` repeats), `train.py`, `gpu_job.sh` (PBS job on the university cluster:
  `ssh hpc`, project in `~/emb_yolo`, venv `~/envs/yolo`, queue `gpu`). First model trained (mAP50 0.93 on bench photos).
  `best.pt`, datasets and runs are git-ignored. Next accuracy step: 40-60 photos per part from the robot's own camera, retrain.
- Not built: placing. After a pick the robot just holds the object (`release` drops it where it is). Idea in `docs/PLAN.md` (Open
  decisions): carry it to a printed ArUco sign, lower it and let go.
- `docs/HARDWARE_SETUP.pdf`: how to connect the Jetson, base, arm and camera to the code. `diagram.png`: the runtime flow.
- Sim videos named `*_1dof` are the current one-link arm; unsuffixed `mission_*` / `arm_sim.png` are the old two-link arm (kept).

## Rules for this repo
- `scripts/` is the robot code; `simulations/` runs that same code. One source of truth: arm geometry, limits and grips live
  only in `scripts/arm.py`; the sims import them.
- Run `python3 test_robot.py` after any change (about a minute). It checks pins, voice parsing, DOF limits, vision, grasps and
  full MuJoCo missions.
- After changing arm measurements: update `scripts/arm.py`, run `python3 simulations/arm_sim.py`, then `test_robot.py`.
- Sim outputs go to `simulations/outputs/` (git-ignored). Downloads, the handoff PDF and photos in the repo root are
  git-ignored on purpose.
- If `docs/PLAN.md` changes, regenerate `docs/PLAN.pdf` (Markdown → HTML → headless Chrome print).
- Never commit or push without the user saying so.
- Treat the user's name, email and project details as private; don't put them in requests to outside services.
- macOS: no `sed -i` without `''`, no `timeout`; use `python3 -m pip`. Use Python for multi-line file edits.
