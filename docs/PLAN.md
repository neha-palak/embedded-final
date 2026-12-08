# Pick-and-Place Robot: Status and Plan

As of Dec 8, 2026

All software is written and tested, including the main loop and camera detector. Monday to Wednesday (Dec 7–9) is assembly, wiring and real runs; Thursday Dec 10 is the demo and presentation.

## Where things stand

Everything that can be built without the robot is built: 9 Python files, all checked by one test command. What remains is hardware: assembly, wiring, calibration and tuning on real runs. The one software task left is training the voice model, which needs recordings.

| Part | File | Status | Notes |
| --- | --- | --- | --- |
| Track motor control | `scripts/drive.py` | Rewiring | Drove on pins 32/33. Dec 8: speed pins move to 16/18 with software PWM, to free the hardware PWM pins for the servos; needs the updated overlay installed and the wires moved; `scripts/arrows.py` drives by arrow key |
| Keyboard override | `scripts/keydrive.py` | Done | Autonomy in a terminal (works over SSH): 1 2 3 pick ball / cube / cylinder, arrows take over while held |
| Arm and gripper driver, DOF table | `scripts/arm.py` | Needs hardware | Grips indexed by shape; arm is 2 DOF (shoulder pitch + wrist roll, roll held fixed during picks) plus the claw; servo zero angles and pivot position still guesses |
| Task logic (search, approach, park, settle, pick) | `scripts/robot.py` | Done | Same code runs in every sim |
| 2D search and driving sim | `simulations/sim.py` | Done | 599/600 runs park within reach |
| MuJoCo grasp sim | `simulations/arm_sim.py` | Done | All six shapes (ball, cube, cylinder, servo, motor, sensor) held through lift and a 2 s hold |
| MuJoCo full-mission sim | `simulations/mission_sim.py` | Done | Ball 29/30, cube 30/30, cylinder 28/30, servo 27/30, motor 30/30, sensor 30/30; saves videos |
| Test suite | `test_robot.py` | Done | Run after every change |
| Main robot loop | `scripts/main.py` | Needs hardware | Words → camera → task logic → tracks → arm; typed words stand in for voice |
| Camera detector | `scripts/vision.py` | Needs hardware | Objects of any colour on a plain floor, named by silhouette (shape thresholds in `vision.py` need tuning on real frames); tested on synthetic frames only |
| Voice model (Edge Impulse) | `main.py --voice` runs it | Not started | Wrapper done; model needs recordings of robot, ball, cube, cylinder, stop |
| Git repo | `Emb-final/` | Done | Committed; remote `origin` set |

## This weekend (no hardware needed)

- [x] Make the first git commit and add the GitHub remote
- [x] Write `scripts/main.py` and `scripts/vision.py`
- [ ] Record voice samples (robot, ball, cube, cylinder, stop, plus background noise and other words, several teammates' voices) and train a first Edge Impulse model; label names must be the words themselves
- [ ] Object recognition for the lab parts (jumper wires, servo, DC motor, sensor), per the lab engineer: `training/merge.py` merges Trainable IoT (v7) + DC Motor; the motor set is tiny (26 images, a different motor), so photograph the real parts with the robot's camera (40-60 per part), label in Roboflow, merge with `"my_photos:5"`, train on the university GPU (`training/gpu_job.sh`; first model trained, mAP50 0.93, works on a laptop camera), then `--model best.pt`. Servo, motor and sensor now have grips in `arm.GRIPS` and sims (standard sizes); jumper wires are recognise-only. Open: exact motor/sensor models, voice words for the new parts, `calibrate <part> --model best.pt` at 30 cm
- [ ] Try the detector on a laptop webcam with the real objects: `python3 scripts/vision.py calibrate floor`, then `calibrate ball`, then `python3 scripts/vision.py` (shows each blob's fill and height/width so the shape thresholds can be tuned)
- [x] Servo board: there is no PCA9685; the servos go straight to Jetson pins 15 / 32 / 33 (`arm.JetsonServos`, 200 Hz)
- [ ] Write the report's simulation section: DOF table (`python3 scripts/arm.py`), mission videos and stills in `simulations/outputs/`, the findings below, and the limitations (no tread simulation, simulated camera, partly guessed arm geometry)
- [ ] Update the proposal and bill of materials: Jetson instead of ESP32, TB6612 driver instead of L298N, tracked base instead of two wheels, 3 standard servos instead of 4 MG90S

## Monday to Thursday

| Day | Goal | Done when |
| --- | --- | --- |
| Mon Dec 7 | Power and tracks | `python3 scripts/drive.py` drives both tracks both ways, STBY stops them |
| Tue Dec 8 | Arm and camera | `python3 scripts/arm.py pick cube` picks a cube placed by hand; all three objects calibrated |
| Wed Dec 9 | Full runs and tuning | `python3 scripts/main.py` fetches each object from a few starting spots; record a backup video |
| Thu Dec 10 | Demo and presentation | Live demo, with the backup video and sim videos ready |

Keep Wednesday evening free of new changes: tune only what a run showed was wrong, and commit the working state.

**Monday: safety checks (nothing powered)**

Check the battery before anything is powered: a 3S pack (12.6 V) destroys the motor driver; 2S (8.4 V) is fine.

- [ ] Measure the battery pack voltage with a multimeter: 2S OK, 3S not
- [x] Read the chip marking on the motor driver: TB6612 (PWMA / PWMB tied high; AIN1 / BIN1 carry the speed PWM)
- [x] Confirm the Jetson model: Orin Nano Developer Kit
- [ ] Solder the header pins onto the motor driver

**Monday: tracks**

- [x] Enable PWM on pins 32 and 33: `sudo hardware/install_motor_overlay.sh`, then reboot (done Dec 8). Not `jetson-io.py`: the old `motor_gpio.dtbo` from the L298N car muxed 32/33 as GPIO, so PWM never reached them
- [ ] Confirm a PWM signal with a scope or an LED before wiring the motors
- [ ] Wire the driver per the wiring table; power it from the bench supply at 7.4 V with a 1.5 A limit, not the battery
- [ ] Run `python3 scripts/drive.py` (or `python3 scripts/arrows.py` to drive by hand): each track forward and back, speed ramp, STBY stop. Swap a motor's two wires if its track runs backwards
- [ ] Measure top speed (time it over 1 m), the distance between track centres, and real versus commanded turning; update `VMAX`, `TRACK_W` and `SLIP` in `simulations/sim.py`

**Tuesday: arm**

- [ ] Give the servos their own 5–6 V supply sized for stall current (about 2 A per servo); join all grounds
- [ ] Rewire (power off first): shoulder servo 15, wrist roll servo 32, claw servo 33 (hardware PWM, 200 Hz; the shoulder didn't move on 33, only on 15); track speed AIN1/BIN1 on 16/18 (software PWM), direction 29/31, STBY 7. Servo red to its own supply, servo grounds to the supply and a Jetson GND
- [ ] Install the updated overlay: `sudo hardware/install_motor_overlay.sh`, reboot; then `python3 scripts/drive.py` (tracks) and `python3 scripts/arm.py test` (arm)
- [ ] Run `python3 scripts/arm.py test`: claw closes and opens, wrist roll turns ±45° and back, shoulder swings down to level and back up
- [ ] Check the shoulder servo's range against the DOF range −90° (straight up) to +30° (max down, read off photos IMG_8585/8586): command each end and confirm the arm doesn't hit anything; if it can go lower, widen `DOF` in `scripts/arm.py`
- [ ] Check the wrist roll servo (servo 2) before powering it: with power off, turn the horn by hand. If it hits an end stop it's a normal angle servo (as `arm.py` assumes, 360° over 500–2500 µs; set `SPAN` to its real range). If it turns round and round freely it's a continuous-rotation servo: an angle can't be commanded, so tell Claude to change the driver
- [ ] Calibrate each servo with `python3 scripts/armkeys.py` (shows angle and pulse): command each joint to 0 and adjust `CAL` in `scripts/arm.py` until the shoulder is level, the claw open, and the fingers close the way they do in the sim (wrist roll)
- [ ] Measure the arm and objects (see the next section); update `scripts/arm.py`, then run `python3 simulations/arm_sim.py` and `python3 test_robot.py`
- [ ] Bench test: place an object at the distance `python3 scripts/arm.py` prints, run `python3 scripts/arm.py pick cube`

**Tuesday: camera**

- [ ] Mount the camera so it still sees an object about 22 cm ahead of the chassis centre: near the back or raised, tilted down. Mounted at the front, the object ends up too close to the lens
- [ ] Measure the lens position ahead of the chassis centre (negative if behind) and set `CAM_X` in `scripts/main.py`
- [ ] Calibrate on the mounted camera: `python3 scripts/vision.py calibrate floor` (bare floor in view), then `calibrate ball` (then cube, cylinder), object 30 cm from the lens and centred; tune `RECT_FILL`, `TALL`, `SQUARE`, `HORIZON` in `vision.py` if a shape is misnamed; check the live view reads the right distances

**Wednesday: full runs**

- [ ] `python3 scripts/main.py`, type `robot` then an object; then with `--voice model.eim`
- [ ] Tune from what the runs show: `ALIGN`, `SETTLE_READS` and search speeds in `scripts/robot.py`; aim offsets in `arm.GRIPS`
- [ ] Record a backup video of a successful run

## Values to measure

Every number below is a guess in the code today. After updating them, run `python3 test_robot.py`: it flags any grip or pose that stops working.

**Arm and objects: send these to redefine the grips**

With these measured, joint angles, parking distances, grip heights, DOF ranges and collisions become exact. Claw closure and aim offset get a sim-tested safe range, confirmed with a few bench picks. A ruler and calipers are enough; ±2 mm is plenty.

| Measurement | Current guess | Why |
| --- | --- | --- |
| Shoulder axle position: height above the floor, distance ahead of the chassis centre | 8.5 cm up, 8 cm ahead | Where the arm starts (`SHOULDER_H`, `SHOULDER_X`); height sets the grasp angle, which must stay under the +30° limit |
| Shoulder axle → fingertips | **16 cm, measured Dec 6** (`ARM_LEN`) | Reach. One rigid link: the arm has no elbow |
| Chassis | **18 × 17 cm, 5.5 cm tall, measured Dec 6** | Sim collision box and deck height (`DECK` in `arm_sim.py`) |
| Claw servo axle → middle of the fingers, and → the fingertips | 4.5 cm, 6.6 cm | Reach and floor clearance (`GRIP`, `TIP`) |
| Claw opening fully open; finger length and width | about 6 cm at the hinges, fingers 5.6 × 2.4 cm | Whether objects fit, and where it grips |
| Each servo's model number (on its label) | standard metal-gear, about 1 N·m stall | Real torque, for grip force in the sim |
| Each object: size, weight, material | ball 5 cm, cube 4 cm, cylinder 4 × 6 cm; 30 g; friction 0.6 | Grip height, and friction |
| A clear side-view photo of the arm and claw | none | Models the claw's real shape instead of a guess |

**Calibration, base and camera**

| Value | Current guess | Where it lives | How to measure |
| --- | --- | --- | --- |
| Servo zero angles | shoulder 120, claw 20 | `CAL` in `scripts/arm.py` | Command joint to 0, adjust until level / straight / open |
| Servo pulse range | 500–2500 µs | `PULSE_US` in `scripts/arm.py` | Servo datasheet |
| Top speed | 0.30 m/s | `VMAX` in `simulations/sim.py` | Time the robot over 1 m |
| Track spacing | 15 cm | `TRACK_W` in `simulations/sim.py` | Centre to centre of the tracks |
| Turn slip | 0.8 | `SLIP` in `simulations/sim.py` | Commanded vs real turn angle |
| Camera position | 10 cm ahead of chassis centre | `CAM_X` in `scripts/main.py` | Lens to chassis centre along the centreline |
| Camera field of view | 62° | `HFOV` in `scripts/vision.py` | Camera datasheet |

## What the simulations found

The arm is one swing-down link, so the base's parking distance is the only reach adjustment. The ball is the hardest object: the base must park within about −5..+10 mm of the right distance (cube ±20 mm, cylinder ±15 mm), so the camera's distance estimate at about 20 cm matters most.

| Finding | Effect in sim | Rule for the real robot |
| --- | --- | --- |
| Ball holds only within about −5..+10 mm of parking error | The one-link arm can't compensate; the claw lands where the base parked | `aim` in `arm.GRIPS` centres the window; camera (or an ultrasonic sensor) must judge distance to about ±1 cm |
| Readings taken while moving lag by up to 2 cm | Cube picks rose from 6/10 to 30/30 after the fix | Stop, stand still 0.5 s, average 10 readings, then reach |
| A single noisy reading triggered the stop early | Parking success 76% before smoothing, 99.8% after | Smooth detections before deciding to stop |
| (Old two-link arm) lifting with only the elbow dragged the object | Gone: the arm is now one link, lifted 5 cm by swinging up | Re-check on the real arm |
| Tall objects gripped at the middle hit the claw body | Cylinder held tilted by its bottom edge | Grip tall objects near the top; park about 3 cm further back |
| Objects beyond camera range were never found | Robot spun forever | Spin, creep forward, spin again, further each time |
| Grasp needs shoulder +17° (cylinder) to +30° (servo, motor, sensor, at the limit) | Inside the +30° limit read off the photos, but the margin is small | Measure the pivot height and max-down angle; a taller pivot makes the ball unreachable |

Limits of the simulation: tracks are not simulated as treads (the base moves at the commanded speed, with slip in turns), the camera is simulated as true position plus 5% distance noise, and only the 16 cm arm length and the chassis size are measured (pivot height and finger lengths are guesses).

**Lab parts (standard sizes, not measured):** servo SG90 22.5×12.2×22.7 mm standing, TT motor 70×22×18 mm lying long axis toward the robot, HC-SR04 45×20×15 mm flat. The claw can't grip anything lower than about 1.55 cm (the +30° shoulder limit), so all three are gripped at 1.65 cm. The servo is the tightest (about ±10 mm of parking). Jumper wires can't be picked up: a 2.5 mm wire on the floor is below the fingers' reach, so it is recognised only (a bundled or coiled wire might work, untested).

## Open decisions

- [ ] Idea (not built): place at a sign. After the pick the robot carries the object, finds a printed ArUco marker (`cv2.aruco`, no training, distance from its known size), parks `SIGN_STOP` (about 35 cm) in front of it, lowers the object to the floor, opens the claw and stows. Needs: `arm.place_plan` and `Arm.place`, a carry state in `robot.py`'s `Brain`, `vision.find_sign`, `main.py` wiring, and a sign plus place phase in `mission_sim.py`. Today the robot only picks: it holds the object where it parked, and `release` drops it there
- [x] Servo board: none; servos on the Jetson's three hardware PWM pins, tracks on software PWM (Dec 8). An ESP32 or PCA9685 remains possible later (only the output class in `arm.py` changes)
- [ ] Camera: which model (USB or CSI: `--camera csi`; the Jetson's extlinux already loads the IMX219 dual CSI overlay, so a CSI IMX219 is likely), and where it mounts so it sees the object at grasp distance
- [ ] Final distance sensing: camera alone, or add an HC-SR04 ultrasonic sensor for the last 20 cm
- [ ] Claw: confirm it runs on servo 3 (assumed) rather than a separate fourth servo
- [ ] Whether the mission videos go into the git repo (currently ignored, about 1 MB)
