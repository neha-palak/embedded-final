# Voice-controlled pick-and-place robot (embedded systems final project)

`README.md` lists every file and how to run it. This file is the current state; `docs/HISTORY.md` has the day-by-day
notes (measurements, setup problems and how they were solved: read it only when needed). `docs/TODO.md` is from Dec 10
and largely outdated.

## Current state (Dec 11, 2026, ~11:00)
The robot picks up the rubber duck: 3 picks in a row around 09:45. Demo objects are now three toys (duck, Bulbasaur,
Charizard); the small lab parts were dropped because picks kept failing.

Run (use the console for the demo; battery connected first):

    ~/envs/robot/bin/python scripts/console.py --camera 0 --model parts.pt

Press Start mission with the duck in front of the robot, facing it. Only one program can use the camera and pins.

The user's way of working: they run it, say "check log" and describe what happened. Logs are in
`simulations/outputs/console_log.csv` (older runs: `console_log_<MMDD_HHMMSS>.csv`; lines with `#` are the
after-pick check). Code changes need a console restart.

### Working chain
`vision.Latest` (newest camera frame only) -> APPROACH steered by the gyro (`console.gyro_steer`) -> SETTLE (still,
re-aim if > 2.6 deg off) -> lift claw -> timed creep holding the settled bearing with the gyro (`gyro.py`, PI) ->
turn on the spot back to that bearing (`square_step`, added Dec 11 11:30, not yet run on the robot) ->
pick -> back up, lower closed claw, camera check, retry up to 3 times if the part is still on the floor.

Proven values (don't retune without a failing log): aim trim 3 cm (`main.CAM_Y`), creep balance 12 %
(`robot.BLIND_TRIM`), creep extra 5 cm (`console.REACH_EXTRA`, raised from 3.5 on Dec 11
~11:55, untried; the sensor gets 0.5 cm more, `console.PART_EXTRA`: it was 1.5 cm less and stopped short once the gyro worked; untried), `gyro.HOLD_K` 0.05, `HOLD_KI` 0.2.

### Not yet confirmed on the real robot
- Spin to search (ticked by default since Dec 11): turns left on the spot at `SPIN_CMD` until the part is seen, no
  forward creep.
- After-pick check in its newer form (any sighting counts, `RETREAT_S` 1.3 s): ran once (09:55 log), said "holding"
  with the duck in 0/10 frames; the user hasn't said if that was right. Watch for a false retry while holding.
- The retry itself after a real miss. Real misses were read as "holding" (0/10 frames) because `blobs()` drops boxes touching the
  picture's edge; fixed ~11:55 (check asks the model directly), untried. Last check frame:
  `simulations/outputs/check_last.jpg`.
- Release: open at REST, back 15 cm (`main.RELEASE_BACK`, timed), then default pose. Console button and main.py
  `release` do it; gui.py alone doesn't back up.

### Open
- Bulbasaur: 3.5 cm tall, 2-2.5 cm wide (measured Dec 11; claw 62 deg, 2 cm up), depth still guessed. Charizard's
  size is all guessed: ask the user to measure it. Neither tried on the robot.
- The duck is gripped by its head, so it must face the robot (3 cm body leaves 5 mm a side in the 4 cm claw).
- `main.py` has the creep hold but not the gyro-steered approach, check or retry.
- **Git repo is corrupt** (empty object `.git/objects/12/3230...`, "bad object HEAD"). Nothing from Dec 9-11 is
  committed. Back up the folder before repairing.
- The `vision.py` in the repo root is the user's older Mac copy, already merged into `scripts/vision.py`.

## Hardware (details in docs/HISTORY.md)
- Jetson Orin Nano; tracked chassis, 2 TT motors on a TB6612; 3 servos on the Jetson PWM pins. Arm: 2 DOF (shoulder
  pitch + wrist roll) + claw, claw opens ~4 cm. MPU-6050 on I2C bus 7 (0x68), used by `scripts/gyro.py`.
- Pins: shoulder 15, wrist 32, claw 33 (200 Hz); track speed 16/18 (software PWM), direction 29/31, STBY 7. Never
  `GPIO.setup()` a pin before `GPIO.PWM()` on it.
- Camera: USB, on the front of the claw (`--camera 0`), lens 23.5 cm ahead of the chassis centre (`main.CAM_X`) and
  3 cm left of the claw centre. It moves with the arm, so detection is only valid in the drive pose. Ground
  calibration (in `scripts/vision_cal.json`) is valid for that pose.
- YOLO runs only under `~/envs/robot/bin/python`; system `python3` has no torch (fine for `test_robot.py`).
- The tracks pull right by a varying amount; that is why the gyro steers.

## Project requirements
- Professor's two explicit asks: a gripper driver indexed by shape (`arm.GRIPS`, `Arm.pick`) and the system's DOF
  defined (`arm.DOF`, printed by `python3 scripts/arm.py`). Not reinforcement learning.
- Placing is not built: after a pick the robot holds the object.

## Rules for this repo
- `scripts/` is the robot code; `simulations/` runs that same code. One source of truth: arm geometry, limits and grips live
  only in `scripts/arm.py`; the sims import them.
- Run `python3 test_robot.py` after any change (about a minute). It checks pins, voice parsing, DOF limits, vision, grasps and
  full MuJoCo missions.
- After changing arm measurements: update `scripts/arm.py`, run `python3 simulations/arm_sim.py`, then `test_robot.py`.
- Sim outputs and run logs go to `simulations/outputs/` (committed since Dec 11, to debug from the Mac). Downloads and photos in the repo root are git-ignored on
  purpose; the handoff PDF is committed under `docs/` (its ignore rule was turned off on Dec 8).
- If `docs/PLAN.md` changes, regenerate `docs/PLAN.pdf` (Markdown → HTML → headless Chrome print).
- Never commit or push without the user saying so.
- Treat the user's name, email and project details as private; don't put them in requests to outside services.
- macOS: no `sed -i` without `''`, no `timeout`; use `python3 -m pip`. Use Python for multi-line file edits.
- Real-track corrections (trim, gyro) go in `console.py` / `main.py`, never in `robot.Brain`: the sim's tracks are
  matched and tests fail otherwise.
