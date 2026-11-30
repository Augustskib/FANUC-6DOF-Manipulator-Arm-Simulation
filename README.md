# FANUC LR Mate 200iD: 6-DOF Arm Simulation

A MATLAB simulation of a FANUC LR Mate 200iD industrial arm drawing circles on the surface of a sphere with a pen tool. The robot is modeled with Denavit-Hartenberg parameters, every pose is solved with inverse kinematics and verified with forward kinematics, and a GUI lets a user pick any circle by latitude, longitude and radius while blocking circles the arm cannot physically draw.

**Demo:** [Part 1 simulation video]([media/Simulation.Video.mp4](https://www.youtube.com/watch?v=yQMmk0m5ZpE))

<!-- Add Part 2 GIFs here, e.g. ![Circle on top of sphere](media/case_B.gif) -->

## Highlights

- 6-DOF kinematic model of a real industrial arm (DH parameters, joint limits from the FANUC datasheet)
- Circle-on-sphere path planning with a pen that stays normal to the surface
- Inverse kinematics with continuity checks: position error under 1 mm, pen direction under 0.5°, no joint jump over 10°
- Interactive GUI (MATLAB App Designer) with a two-layer reachability check
- Workspace analysis of which circle centers and sizes the arm can draw

## Robot Model

<img src="documentation/DH_frames.png" alt="DH frames of the FANUC LR Mate 200iD" width="420">

| Joint | θ | d (mm) | a (mm) | α | Offset |
|:-:|:-:|:-:|:-:|:-:|:-:|
| 1 | θ1 | 330 | 50 | -π/2 | 0 |
| 2 | θ2 | 0 | 330 | 0 | -π/2 |
| 3 | θ3 | 0 | 35 | -π/2 | 0 |
| 4 | θ4 | 335 | 0 | π/2 | 0 |
| 5 | θ5 | 0 | 0 | -π/2 | 0 |
| 6 | θ6 | 80 | 0 | 0 | 0 |

- **Tool:** 100 mm pen along the flange z-axis
- **Joint limits:** J1 ±170°, J2 -100° to 145°, J3 -205° to 215°, J4 ±190°, J5 ±125°, J6 ±360° (totals match the FANUC datasheet)

Full DH tables, derivations and robot specs are in [`documentation/`](documentation).

## How It Works

### Part 1: Drawing a circle on a sphere

A circle on a sphere with center **C** and radius **R** is defined by a unit direction **a** from the sphere center and an angle β. With two unit vectors **u**, **v** spanning the circle's plane, each point is:

```
P(θ) = C + R·cos(β)·a + R·sin(β)·(u·cos θ + v·sin θ)
```

At every point the pen points into the sphere along the surface normal, giving a full 4×4 target pose. The path is sampled at 100 points and solved with `ikcon` (joint-limit aware IK), seeding each point with the previous solution so the motion stays smooth. A search script (`ParameterCheck.m`) tested candidate sphere positions inside the arm's 717 mm reach and kept the first one that passed every check: center (450, 50, 150) mm, radius 100 mm.

### Part 2: GUI with reachability check

The user enters the circle center as **latitude/longitude** on the sphere and a **radius**:

```
a = [cos(lat)·cos(lon), cos(lat)·sin(lon), sin(lat)]
β = asin(r / R)
```

A circle is only drawn if it passes two layers of checks:

1. **Input limits** in the GUI fields: latitude ±90°, longitude ±180°, 0 < r < 100 mm
2. **Full IK check** of all 100 points before any motion, with the same accuracy and smoothness checks as Part 1

To make the IK check reliable (not just fast), the solver verifies every point with forward kinematics as it goes, retries a failed point from nudged starting guesses, keeps several distinct arm postures for the first point, and also reaches the first point by stepping there gradually from the home pose. Rejected circles show the reason in a popup.

## Results

Reachability for different circle centers and radii (100 points each):

| Lat (°) | Lon (°) | r = 20 mm | r = 40 mm | r = 50 mm |
|:-:|:-:|:-:|:-:|:-:|
| 43.4 | -106.7 | ✅ | ✅ | ✅ (max 51 mm) |
| 85 | -106.7 | ✅ | ✅ | ❌ 76/100 |
| 0 | -106.7 | ✅ | ✅ | ✅ |
| 30 | -80 | ✅ | ✅ | ❌ 56/100 |
| 30 | -140 | ✅ | ❌ | |
| 60 | -150 | ❌ 81/100 | | |
| 60 | -60 | ❌ no IK | | |

The arm can draw on the side of the sphere around longitude -80° to -140°, from the equator to the top. Most reachable centers allow a radius of 40 to 50 mm.

## Running It

**Requirements**
- MATLAB with the Optimization Toolbox (used by `ikcon`)
- [Peter Corke's Robotics Toolbox for MATLAB](https://petercorke.com/toolboxes/robotics-toolbox/) on the MATLAB path

**Part 1:** open `part1/` in MATLAB and run `fanuc_sphere_circle_simulation.m`.

**Part 2:** open `part2/` in MATLAB and run `app1` (or open `app1.mlapp` and press Run). Enter a latitude, longitude and radius, then press **Draw**. The defaults reproduce the Part 1 circle.

## Project Structure

```
├── part1/
│   ├── fanuc_sphere_circle_simulation.m   Part 1 simulation
│   └── ParameterCheck.m                   sphere position search
├── part2/
│   ├── app1.mlapp                         GUI (App Designer)
│   ├── setupRobot.m                       robot model and sphere settings
│   ├── solveCircle.m                      path planning, IK and checks
│   └── animateCircle.m                    animation
├── documentation/                         DH diagram and tables, math, robot specs
├── media/                                 demo video
└── archive/                               earlier experiments
```

## Limitations

- Only the pen tip is checked; collisions between the arm and the sphere are not modeled.
- The reachability check is numerical: a pass proves the circle can be drawn, but a fail only means the solver found no path.
- Random IK guesses use a fixed seed (`rng(1)`), so results are repeatable.

## Team

Built for EEL 4660 Robotic Systems at the University of Central Florida (Fall 2026) by [August](https://github.com/Augustskib) and [PARTNER NAME].
