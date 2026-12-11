"""Full mission in MuJoCo: hear "robot, <object>", search, drive there, line up, pick it up.

Runs the same robot.py brain and drive.py pin logic as the real robot. The treads aren't simulated:
the base moves at the speed the two tracks command (skid-steer with slip, as in sim.py).
The arm, claw and objects are full physics. The arm reaches for the distance the detector measured.

python3 mission_sim.py cube           # run, print the timeline, save outputs/mission_cube.mp4 and .png
mjpython mission_sim.py cube --view   # watch it live
"""
import math, os, random, subprocess, sys

import mujoco
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))  # the robot code the sims run
import arm, arm_sim, drive, sim
from robot import Brain, OBJECTS

# robot starts at 0,0 facing +x; all objects outside the camera's 60 deg view, so it has to search
LAYOUT = {"ball": (0.5, 0.55), "cube": (0.6, -0.65), "cylinder": (-0.45, 0.6),
          "servo": (-0.6, -0.5), "motor": (0.1, 0.95), "sensor": (-0.95, 0.05),
          # flat parts the claw can only grip across their narrow side: placed facing the robot's approach (yaw deg =
          # direction from the start), as in the demo: LCD long side toward the robot, matrix square to it
          "lcd": (0.15, -0.95, -81), "matrix": (-0.3, -0.9, -108), "joystick": (0.9, 0.8, 42),
          "duck": (-0.9, 0.5), "bulbasaur": (-0.2, 1.25), "charizard": (-0.95, -0.85)}  # Dec 11 toys
CTRL_EVERY = round(sim.DT / 0.002)  # brain at 20 Hz, physics at 500 Hz


def mission(target, seed=0, on_step=None, timeout=90):
    model = mujoco.MjModel.from_xml_string(arm_sim.build(LAYOUT, mobile=True))
    data = mujoco.MjData(model)
    rng, g, brain = random.Random(seed), drive.FakeGPIO(), Brain()
    tracks = drive.Tracks(g)
    for w in ("robot", target):
        brain.hear(w)
    joints = [data.actuator(n) for n in ("shoulder", "f1")]
    for a, v in zip(joints, (arm.REST, arm_sim.CLAW_OPEN)):
        a.ctrl[:] = v
        data.joint(a.name).qpos[:] = v  # start already stowed
    data.joint("f-1").qpos[:] = arm_sim.CLAW_OPEN
    mujoco.mj_forward(model, data)  # body positions are all zero until computed once
    keys, state, log, step = None, None, [], 0
    while data.time < timeout:
        th = data.joint("bth").qpos[0]
        if keys is None and step % CTRL_EVERY == 0:
            pose = (data.joint("bx").qpos[0], data.joint("by").qpos[0], th)
            det = sim.detect(pose, data.body(target).xpos[:2], rng)
            tracks.set(*brain.step(det))
            if brain.state != state:
                state = brain.state
                log.append((data.time, state))
            if state == "DONE":  # parked: reach for where the (smoothed) detector says the object is
                keys = arm_sim.sim_keys(arm.plan(target))  # same plan the real Arm.pick plays
                keys[:, 0] += data.time
                dx, dy = data.body(target).xpos[:2] - pose[:2]
                ahead, side = dx * math.cos(th) + dy * math.sin(th), -dx * math.sin(th) + dy * math.cos(th)
                log.append((data.time, f"PICK: object {ahead * 100:.1f} cm ahead (camera said "
                                       f"{brain.dist * 100:.1f}), {side * 100:+.1f} cm sideways"))
        vl = sim.track_speed(g, drive.LEFT_PWM, drive.LEFT_DIR) * sim.VMAX
        vr = sim.track_speed(g, drive.RIGHT_PWM, drive.RIGHT_DIR) * sim.VMAX
        v, w = (vl + vr) / 2, (vr - vl) / sim.TRACK_W * sim.SLIP
        data.actuator("vx").ctrl[:], data.actuator("vy").ctrl[:] = v * math.cos(th), v * math.sin(th)
        data.actuator("vth").ctrl[:] = w
        if keys is not None:
            for a, i in zip(joints, (1, 2)):
                a.ctrl[:] = np.interp(data.time, keys[:, 0], keys[:, i])
            if data.time > keys[-1, 0]:
                break
        mujoco.mj_step(model, data)
        step += 1
        if on_step:
            on_step(model, data)
    held = data.body(target).xpos[2] > arm_sim.SHAPES[target][1] + 0.03
    return held, log, model, data


if __name__ == "__main__":
    target = next((a for a in sys.argv[1:] if a in OBJECTS), "cube")
    if "--view" in sys.argv:
        import time, mujoco.viewer
        viewer = None

        def show(m, d):
            global viewer
            viewer = viewer or mujoco.viewer.launch_passive(m, d)
            if d.time % 0.02 < 0.002:  # sync at ~50 fps, real time
                viewer.sync(); time.sleep(0.02)
        mission(target, on_step=show)
        while viewer and viewer.is_running():
            time.sleep(0.05)
        sys.exit()

    W, H, FPS = 640, 480, 30
    cam, frames, stills = mujoco.MjvCamera(), [], {}
    cam.distance, cam.elevation = 0.9, -30
    renderer = None

    def record(m, d):
        global renderer
        if d.time * FPS % 1 < 0.002 * FPS:
            renderer = renderer or mujoco.Renderer(m, H, W)
            cam.lookat[:] = (d.body("base").xpos[0] + 0.1, d.body("base").xpos[1], 0.05)
            cam.azimuth = 200 + math.degrees(d.joint("bth").qpos[0]) * 0.3  # follow loosely
            renderer.update_scene(d, cam)
            frames.append(renderer.render().copy())

    held, log, model, data = mission(target, on_step=record)
    for t, s in log:
        print(f"{t:5.1f} s  {s}")
    print(f"{'PICKED UP' if held else 'FAILED'} {target} in {data.time:.1f} s ({len(frames)} frames)")

    os.makedirs(arm_sim.OUT, exist_ok=True)
    video = os.path.join(arm_sim.OUT, f"mission_{target}.mp4")
    ff = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
                           "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-pix_fmt", "yuv420p", video],
                          stdin=subprocess.PIPE)
    for f in frames:
        ff.stdin.write(f.tobytes())
    ff.stdin.close(); ff.wait()
    print("saved", video)

    import matplotlib.pyplot as plt  # contact sheet: 6 evenly spaced moments
    idx = np.linspace(0, len(frames) - 1, 6).astype(int)
    fig, axs = plt.subplots(2, 3, figsize=(13, 7))
    for ax, i in zip(axs.flat, idx):
        ax.imshow(frames[i]); ax.set_title(f"t = {i / FPS:.1f} s"); ax.axis("off")
    f = os.path.join(arm_sim.OUT, f"mission_{target}.png")
    plt.tight_layout(); plt.savefig(f, dpi=90); print("saved", f)
