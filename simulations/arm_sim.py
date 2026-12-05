"""MuJoCo grasp sim: base parked in front of the object (tracks aim it), 3-servo arm picks each shape.

Arm (from the photo): servo 1 shoulder at the front of the deck, servo 2 elbow, servo 3 claw.
No base turn: the tracks point the arm at the object. Both lifting joints pitch up/down.

python3 arm_sim.py               # sweep claw closure per shape, print what holds, save outputs/arm_sim.png
mjpython arm_sim.py --view cube  # watch it in the 3D viewer (macOS needs mjpython for the viewer)

Chassis: meshes from "Tank Prototype v1" by philipp14 (thingiverse.com/thing:3612650, CC BY), a ProtoTank
remix close to ours, in cad/. Arm geometry and grips come from arm.py; objects here are guesses.
"""
import math, os, sys

import mujoco
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))  # the robot code the sims run
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "outputs")  # videos and images go here
from arm import DOF, FORE, SHOULDER_H, SHOULDER_X, UPPER, plan, poses, stop_distance

CAD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "cad")
DECK = 0.053      # top of the deck plate; side pods are 40 mm tall, centred 33 mm up (on 12 mm track links)
POD_Z, POD_HALF, END_R = 0.033, 0.0654, 0.0262  # pod centre height, straight half-length, track path radius
CLAW_OPEN = math.radians(40)  # each finger, from parallel, when the claw is open (closure 0)

# name: (MJCF geom, centre height). Grip height, aim and closure per shape live in arm.GRIPS.
SHAPES = {
    "ball":     ('type="sphere" size="0.025"', 0.025),
    "cube":     ('type="box" size="0.02 0.02 0.02"', 0.020),
    "cylinder": ('type="cylinder" size="0.02 0.03"', 0.030),
}


def sim_keys(keys):
    """arm.plan keyframes -> array whose last column is the sim's finger angle (open minus closure)."""
    k = np.array(keys, dtype=float)
    k[:, 3] = CLAW_OPEN - k[:, 3]
    return k


def chassis():
    """Visual-only mesh geoms for the tracked base (STLs are in mm, in their print orientation)."""
    vis = 'contype="0" conaffinity="0" mass="0"'
    grey, yellow = 'rgba="0.45 0.45 0.48 1"', 'rgba="0.9 0.65 0.1 1"'
    g = [f'<geom type="mesh" mesh="deck" pos="0.0699 -0.0503 {DECK - 0.004}" {vis} {grey}/>']
    for s in (1, -1):  # side pods: frame thickness (print z) points inward, frame height (print y) points up
        for mesh, y in (("inner", 0.0667), ("outer", 0.0852)):
            g.append(f'<geom type="mesh" mesh="{mesh}" pos="0 {s * y} {POD_Z}" euler="{s * 1.5708} 0 0" {vis} {grey}/>')
    # 32 links per side around the stadium-shaped pod; link print axes: x along track, y across, z outward
    straight, n = 2 * POD_HALF, 32
    perim = 2 * straight + 2 * math.pi * END_R
    centre = np.array([0.0065, 0.0175, -0.0038])  # link mesh centre in its own frame (m)
    for k in range(n):
        s_ = k * perim / n
        if s_ < straight:                            # top, heading forward
            p, t = (-POD_HALF + s_, POD_Z + END_R), (1, 0)
        elif s_ < straight + math.pi * END_R:        # front curve, heading down
            a = (s_ - straight) / END_R
            p, t = (POD_HALF + END_R * math.sin(a), POD_Z + END_R * math.cos(a)), (math.cos(a), -math.sin(a))
        elif s_ < 2 * straight + math.pi * END_R:    # bottom, heading back
            p, t = (POD_HALF - (s_ - straight - math.pi * END_R), POD_Z - END_R), (-1, 0)
        else:                                        # back curve, heading up
            a = (s_ - 2 * straight - math.pi * END_R) / END_R
            p, t = (-POD_HALF - END_R * math.sin(a), POD_Z - END_R * math.cos(a)), (-math.cos(a), math.sin(a))
        R = np.array([[t[0], 0, -t[1]], [0, 1, 0], [t[1], 0, t[0]]])  # columns: along, across, outward
        q = np.zeros(4); mujoco.mju_mat2Quat(q, R.flatten())
        for side in (1, -1):
            pos = np.array([p[0], side * 0.0677, p[1]]) - R @ centre
            g.append(f'<geom type="mesh" mesh="link" pos="{pos[0]:.4f} {pos[1]:.4f} {pos[2]:.4f}" '
                     f'quat="{" ".join(f"{v:.4f}" for v in q)}" {vis} {yellow}/>')
    # one hidden box for collisions, so the arm can't pass through the chassis
    g.append(f'<geom type="box" pos="0 0 {DECK / 2 + 0.0025}" size="0.11 0.095 {DECK / 2 - 0.0025}" mass="1" rgba="0 0 0 0"/>')
    return "\n      ".join(g)


def parked(name):
    """The object alone, where the base would have stopped for it."""
    return {name: (stop_distance(name), 0.0)}


def build(objects, mobile=False):
    """objects: {shape: (x, y)}. mobile: base gets x/y/heading joints driven by velocity actuators
    (the tracks' commanded motion; treads themselves aren't simulated)."""
    objs = "".join(f'<body name="{n}" pos="{x:.4f} {y:.4f} {SHAPES[n][1]}"><freejoint/>'
                   f'<geom {SHAPES[n][0]} mass="0.03" rgba="0.9 0.5 0.1 1"/></body>' for n, (x, y) in objects.items())
    joints = ('<joint name="bx" type="slide" axis="1 0 0"/><joint name="by" type="slide" axis="0 1 0"/>'
              '<joint name="bth" axis="0 0 1"/>') if mobile else ""
    motors = ('<velocity name="vx" joint="bx" kv="200"/><velocity name="vy" joint="by" kv="200"/>'
              '<velocity name="vth" joint="bth" kv="20"/>') if mobile else ""
    alu, black = 'rgba="0.75 0.75 0.78 1"', 'rgba="0.1 0.1 0.1 1"'
    rng = lambda j: " ".join(f"{math.radians(v):.4f}" for v in DOF[j][2])  # joint limits from the DOF table
    finger = lambda s: (
        f'<body name="f{s}" pos="0.01 {0.03 * s} 0"><joint name="f{s}" axis="0 0 {s}" range="-0.5 0.8" '
        f'damping="0.02" armature="0.0005"/><geom type="box" pos="0.028 {-0.004 * s} 0" '
        f'size="0.028 0.003 0.012" mass="0.01" {alu}/></body>')
    return f"""
<mujoco model="pick robot">
  <compiler angle="radian" meshdir="{CAD}"/>
  <asset>
    <mesh name="deck" file="simpleBaseFrame.stl" scale="0.001 0.001 0.001"/>
    <mesh name="inner" file="ProtoTank_trackinnerFrame2.stl" scale="0.001 0.001 0.001"/>
    <mesh name="outer" file="ProtoTank_TrackOuterFrame2.stl" scale="0.001 0.001 0.001"/>
    <mesh name="link" file="track2.stl" scale="0.001 0.001 0.001"/>
  </asset>
  <option timestep="0.002" cone="elliptic" impratio="10" integrator="implicitfast"/>  <!-- stops grasped objects creeping (MuJoCo's grasping advice) -->
  <default><geom friction="0.6 0.005 0.0001"/></default>
  <worldbody>
    <light pos="0.3 -0.3 1" dir="-0.3 0.3 -1" directional="true"/>
    <geom type="plane" size="3 3 0.1" rgba="0.85 0.85 0.85 1"/>
    <body name="base">
      {joints}
      {chassis()}
      <geom type="box" pos="{SHOULDER_X - 0.01} 0 {(DECK + SHOULDER_H) / 2}" size="0.02 0.025 {(SHOULDER_H - DECK) / 2 + 0.01}" {alu}/>
      <body name="upper" pos="{SHOULDER_X} 0 {SHOULDER_H}">
        <joint name="shoulder" axis="0 1 0" range="{rng('shoulder')}" damping="0.2" armature="0.001"/>
        <geom type="box" size="0.02 0.02 0.02" mass="0.06" {black}/>
        <geom type="box" pos="{UPPER / 2} 0 0" size="{UPPER / 2} 0.022 0.004" mass="0.03" {alu}/>
        <body name="fore" pos="{UPPER} 0 0">
          <joint name="elbow" axis="0 1 0" range="{rng('elbow')}" damping="0.2" armature="0.001"/>
          <geom type="box" size="0.02 0.02 0.02" mass="0.06" {black}/>
          <geom type="box" pos="{FORE / 2} 0 0" size="{FORE / 2} 0.022 0.004" mass="0.03" {alu}/>
          <body name="claw" pos="{FORE} 0 0">
            <geom type="box" size="0.02 0.02 0.012" mass="0.06" {black}/>
            {finger(1)}{finger(-1)}
          </body>
        </body>
      </body>
    </body>
    {objs}
  </worldbody>
  <contact><exclude body1="base" body2="upper"/></contact>
  <equality><joint joint1="f-1" joint2="f1" polycoef="0 1 0 0 0"/></equality>
  <actuator>  <!-- servos: position control, torque capped near a standard metal-gear servo's stall -->
    <position name="shoulder" joint="shoulder" kp="15" forcerange="-1 1"/>
    <position name="elbow" joint="elbow" kp="15" forcerange="-1 1"/>
    <position name="f1" joint="f1" kp="2" forcerange="-0.3 0.3"/>
    {motors}
  </actuator>
</mujoco>"""


def run(name, close=None, data=None, on_step=None, model=None, dist=None):
    """Parked pick. close: claw closure override (deg); dist: where the arm thinks the object is."""
    model = model or mujoco.MjModel.from_xml_string(build(parked(name)))
    data = data or mujoco.MjData(model)
    keys, z0 = sim_keys(plan(name, dist, close)), SHAPES[name][1]
    while data.time < keys[-1, 0]:
        data.ctrl[:] = [np.interp(data.time, keys[:, 0], keys[:, i]) for i in (1, 2, 3)]
        mujoco.mj_step(model, data)
        if on_step:
            on_step(data)
    return data.body(name).xpos[2] > z0 + 0.03, model, data  # still lifted at the end = held


if __name__ == "__main__":
    from arm import GRIPS
    if "--view" in sys.argv:
        import time, mujoco.viewer
        name = sys.argv[-1] if sys.argv[-1] in SHAPES else "cube"
        model = mujoco.MjModel.from_xml_string(build(parked(name)))
        data = mujoco.MjData(model)
        with mujoco.viewer.launch_passive(model, data) as v:
            run(name, None, data, lambda d: (v.sync(), time.sleep(model.opt.timestep)), model)
            while v.is_running():
                time.sleep(0.05)
        sys.exit()

    for name in SHAPES:
        s, e = (round(math.degrees(v)) for v in poses(name)["grasp"])
        print(f"{name:9s} grasp: base stops with object {stop_distance(name) * 100:.1f} cm ahead of chassis centre, "
              f"shoulder {s} deg, elbow {e} deg (+ve = down)")
    sweep = range(5, 75, 5)
    print("claw closure (deg from open):", " ".join(f"{c:3d}" for c in sweep))
    for name in SHAPES:
        held = [run(name, c)[0] for c in sweep]
        print(f"{name:9s}                    ", " ".join("  Y" if h else "  ." for h in held))

    import matplotlib.pyplot as plt
    cam = mujoco.MjvCamera()
    cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = (0.1, 0, 0.07), 0.5, 230, -15
    fig, axs = plt.subplots(1, 3, figsize=(13, 3.6))
    for ax, name in zip(axs, SHAPES):
        _, model, data = run(name)
        r = mujoco.Renderer(model, 360, 480)
        r.update_scene(data, cam); ax.imshow(r.render())
        ax.set_title(f"{name}, claw {GRIPS[name]['close']} deg, after lift")
        ax.axis("off")
    os.makedirs(OUT, exist_ok=True); f = os.path.join(OUT, "arm_sim.png")
    plt.tight_layout(); plt.savefig(f, dpi=110); print("saved", f)
