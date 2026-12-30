# Experiment 3: GUI, Actors, Fuel Models and URDF Files in Gazebo

**Session plan:** Labs 5–6 | **Software:** Gazebo Fortress (+ ROS 2 Humble optional)

| File | Purpose |
|---|---|
| `expt3_actor_clockwise.sdf` | Task 1: walking actor on a 4 m square, **clockwise**, 1 m/s, always facing its walking direction |
| `expt3_fuel_world.sdf` | Task 2: world built from Gazebo Fuel models (table, chair, Coke, mine-cart engine, cone, radio) |
| `expt3_empty_world.sdf` | Task 3: empty world named `empty` for spawning the URDF |
| `rrbot.urdf` | Task 3: the RRBot two-link arm from the Gazebo Fortress `spawn_urdf` tutorial (gazebosim/docs) |

> The first run downloads meshes from fuel.gazebosim.org, so internet is needed once. Models are then cached in `~/.ignition/fuel`.

## Part 1: Manipulating the GUI (no file needed)
```bash
ign gazebo empty.sdf
```
1. Insert a box, sphere, cylinder, capsule and ellipsoid from the top-left toolbar. Add a point light and a spot light.
2. **Select** (Esc) → **Translate** (T) → **Rotate** (R). Red/green/blue handles = x/y/z (roll/pitch/yaw).
3. Hold **Shift** while dragging to snap. Change the snap values from the ⋮ menu → *Transform control*.
4. Open ⋮ → *View Angle*, *Align Tool*, *Grid Config* and *Component Inspector*. Change the grid cell size and read a model's pose.
5. Expand a model in the **Entity tree** to see its links, visuals and collisions.

## Task 1: Actor moving clockwise
```bash
ign gazebo -r expt3_actor_clockwise.sdf
```
Clockwise when viewed from above (z up): +x → −y → −x → +y, so every corner is a **right** turn.

| Leg | From → To | Yaw (rad) | Time (s) | Speed |
|---|---|---|---|---|
| 1 | (0,0) → (4,0) | 0 | 0 → 4 | 1 m/s |
| turn | at (4,0) | 0 → −π/2 | 4 → 4.6 | — |
| 2 | (4,0) → (4,−4) | −π/2 | 4.6 → 8.6 | 1 m/s |
| 3 | (4,−4) → (0,−4) | −π | 9.2 → 13.2 | 1 m/s |
| 4 | (0,−4) → (0,0) | −3π/2 | 13.8 → 17.8 | 1 m/s |

The yaw values form one continuous, decreasing sequence, so Gazebo interpolates every corner as a 90° right turn.
`<interpolate_x>true</interpolate_x>` ties the leg animation to the distance walked, so the feet do not slide.
Submit the `.sdf` file and a screen recording (Ubuntu: Ctrl + Shift + Alt + R).

## Task 2: Models from Fuel
```bash
ign gazebo expt3_fuel_world.sdf
```
There are three ways to bring a Fuel model in (show all three in the lab):
1. **Resource Spawner plugin** (⋮ → Resource Spawner → *Fuel resources*): download with the cloud icon, then click to place.
2. **Download locally**: extract into `~/my-local-models/<model>` (it must contain `model.config`, `model.sdf`, `meshes/`), then
   `export IGN_GAZEBO_RESOURCE_PATH=~/my-local-models` (Harmonic: `GZ_SIM_RESOURCE_PATH`) and include it as `<uri>model://<model></uri>`.
3. **Copy the SDF snippet** with the `<>` button on the model's Fuel page and paste it into the world (that is what this file does).

## Task 3: Spawn a URDF model
```bash
ign gazebo expt3_empty_world.sdf          # world name is "empty"; press Play
# terminal 2 (use the absolute path to rrbot.urdf):
ign service -s /world/empty/create --reqtype ignition.msgs.EntityFactory \
  --reptype ignition.msgs.Boolean --timeout 1000 \
  --req "sdf_filename: \"$(pwd)/rrbot.urdf\", name: \"urdf_model\""
```
With ROS 2 Humble you can use `ros2 run ros_gz_sim create -world empty -file $(pwd)/rrbot.urdf -name rrbot` instead.
The arm swings under gravity because its joints are `continuous` and nothing drives them.

Useful checks:
```bash
check_urdf rrbot.urdf                 # sudo apt install liburdfdom-tools ; prints the link/joint tree
ign sdf -p rrbot.urdf > rrbot.sdf     # see how Gazebo converts URDF to SDF
```
The `<gazebo>` blocks in `rrbot.urdf` refer to Gazebo-classic ROS plugins. Fortress ignores them (you may see warnings), and the arm still loads.

## Student tasks to record
1. Make the actor walk the same square counter-clockwise at 2 m/s. Which waypoints and times change?
2. Add a second actor that walks back and forth along a 6 m line.
3. Build a small "warehouse" world from Fuel models (shelves, boxes, a pallet) and submit the `.sdf` with a screenshot.
4. Write the link/joint tree of `rrbot.urdf` as a diagram (world → link1 → link2 → link3 + sensors).

## Viva questions
1. How is an actor different from a model? Why does gravity not act on it?
2. What do `id`, `type` and `tension` mean in `<trajectory>`?
3. How do you set the speed of an actor in a scripted trajectory?
4. URDF vs SDF: name two things SDF can describe that URDF cannot (worlds, lights, multiple models, closed loops…).
5. What does the `create` service do? Which message type does it take?
6. What is Gazebo Fuel, and how does Gazebo find locally downloaded models?

## Journal checklist (3 marks)
Aim · theory (GUI tools, actors, Fuel, URDF) · `.sdf` listings · screenshots/recordings for Tasks 1–3 · URDF tree diagram · reflection.
