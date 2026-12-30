# Experiment 1: Introduction to Robot Simulators

**Session plan:** Labs 1–2 | **Software:** Gazebo Fortress (main), Webots, CoppeliaSim | **Files:** `expt1_physics_playground.sdf`

## Aim
Install a robot simulator, explore its interface, load a basic environment with a simple robot, and change
physics settings (gravity, friction, time step) to see how they affect the simulation.

## 1. Installation (Ubuntu 22.04)

**Option A: Gazebo Fortress on its own**
```bash
sudo apt-get update && sudo apt-get install -y lsb-release wget gnupg
sudo wget https://packages.osrfoundation.org/gazebo.gpg -O /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt-get update && sudo apt-get install -y ignition-fortress
ign gazebo shapes.sdf          # quick test with a built-in world
```

**Option B: ROS 2 Humble is already installed.** This installs Fortress and the ROS–Gazebo bridge that Experiments 2 and 4 use:
```bash
sudo apt install ros-humble-ros-gz
```

**Webots:** `sudo snap install webots` (or the .deb from cyberbotics.com).
**CoppeliaSim:** download the EDU tarball from coppeliarobotics.com, extract it, then run `./coppeliaSim.sh`.

> Using Gazebo Harmonic (`gz sim`) instead of Fortress? Convert any SDF in this lab with
> `sed -e 's/ignition-gazebo-/gz-sim-/g' -e 's/ignition::gazebo::/gz::sim::/g' -e 's/ignition\.msgs\./gz.msgs./g' -e 's/ignition-gui>/gz-gui>/g' in.sdf > out.sdf`
> and replace `ign gazebo` with `gz sim` and `ign topic` with `gz topic`.

## 2. Explore the interface
```bash
ign gazebo shapes.sdf        # built-in demo world
ign gazebo --help            # command-line options
```
Identify these on screen and note them in your journal: **3D View**, **World control** (play/pause/step, bottom-left),
**World stats** (sim time, real time, real-time factor RTF, iterations, bottom-right), **Entity tree**,
**Component inspector**, and the **shape/light insertion** toolbar.

## 3. Run the physics playground
```bash
cd expt1
ign gazebo expt1_physics_playground.sdf     # then press Play (bottom-left)
```
The world contains:

| Object | What to observe | Expected result |
|---|---|---|
| 3 ramps at θ = 20° (tan θ = 0.364) with blocks of μ = 0.1, 0.3, 0.6 | Which blocks slide? | A block slides when μ < tan θ: blocks with **μ = 0.1 and 0.3 slide**, **μ = 0.6 stays** |
| 3 spheres of 0.1, 1 and 10 kg dropped from 3 m | Do they land together? | Yes. Without air drag, fall time t = √(2h/g) ≈ 0.78 s whatever the mass |
| Pendulum, L = 1 m, released from 45° | Measure the period with the sim clock | Small-angle T₀ = 2π√(L/g) = 2.006 s; at 45° amplitude T ≈ T₀(1 + θ₀²/16) ≈ 2.08 s |
| Blue two-wheel robot (`vehicle_blue`) | Click in the 3D view, drive with the arrow keys (space = stop) | Robot moves; DiffDrive turns `/cmd_vel` into wheel speeds |

## 4. Look at topics and services (open a second terminal)
```bash
ign topic -l                                   # list all topics
ign topic -e -t /cmd_vel                       # echo velocity commands while you press arrow keys
ign topic -e -t /world/physics_playground/stats   # simulation statistics
ign service -l                                 # list services
ign topic -t /cmd_vel -m ignition.msgs.Twist -p "linear: {x: 0.5}, angular: {z: 0.3}"   # drive in a circle
```

## 5. Student tasks
1. Edit `<gravity>` to the Moon's value `0 0 -1.62`, re-run, and measure the new pendulum period. Compare with 2π√(L/g).
2. Change the friction of ramp 2 and its block to μ = 0.4. Predict the result first, then verify it.
3. Change `<max_step_size>` to 0.01 and `<real_time_factor>` to 2. What happens to the RTF shown in World stats, and to the smoothness of the motion?
4. Use the shape toolbar to insert a box and a sphere, then use the Component inspector to read their poses.
5. Open the same kind of scene in Webots or CoppeliaSim (a built-in sample world) and fill in the comparison table below.

| Feature | Gazebo | Webots | CoppeliaSim |
|---|---|---|---|
| Physics engine(s) | DART (default), Bullet, TPE | ODE (customised) | Bullet, ODE, Vortex, Newton, MuJoCo |
| Model format | SDF / URDF | PROTO / VRML-like | .ttt scenes, URDF import |
| Scripting | C++, Python via ROS 2 | C, C++, Python, Java, MATLAB | Lua, Python, C++ API, remote API |
| ROS 2 support | Native (ros_gz) | webots_ros2 | ROS 2 interface plugin |

## 6. Viva questions
1. What are the three main parts of a robot simulator (physics engine, rendering engine, control interface), and what does each do?
2. Kinematic vs dynamic simulator: give a task that needs each.
3. What is the real-time factor? Why can it drop below 1?
4. Why does the μ = 0.3 block slide on a 20° ramp? Derive the condition μ < tan θ.
5. What does `max_step_size` trade off?
6. Name two limits of simulation compared with real hardware (the reality gap).

## Journal checklist (3 marks)
Aim · theory (simulator types and architecture) · installation steps · screenshots of the GUI and playground ·
observation table (ramp, spheres, pendulum period measured vs theory) · comparison table · reflection on the reality gap.
