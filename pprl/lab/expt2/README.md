# Experiment 2: Robot Models in the Simulator — Designing a Simple Robot and its Environment

**Session plan:** Labs 3–4 | **Software:** Gazebo Fortress, ROS 2 Humble (for Task 5)

| File | Purpose |
|---|---|
| `expt2_world_demo.sdf` | Step 1: an empty world built from scratch (physics, plugins, GUI, sun, ground) |
| `expt2_four_wheel_robot.sdf` | Tasks 1–2: four-wheel robot (red chassis, red wheels), DiffDrive, keyboard teleop |
| `expt2_sensor_world.sdf` | Tasks 3–5: same robot + IMU + lidar, C-shaped wall with contact sensors |
| `expt2_lidar_avoider.py` | Task 5: ROS 2 node that reads `/lidar` and publishes `/cmd_vel` to avoid the wall |
| `expt2_bringup.launch.py` | Task 5: one launch file that starts Gazebo, the bridge and the avoider |

## Step 1: Create a world with SDF
```bash
ign gazebo expt2_world_demo.sdf
```
Open the file and name each block in your journal: `<physics>`, the server plugins (Physics, UserCommands, SceneBroadcaster),
the `<gui>` plugins (MinimalScene, GzSceneManager, InteractiveViewControl, WorldControl, WorldStats, EntityTree, …),
`<light>` and the `ground_plane` model. Check any SDF with `ign sdf -k <file>.sdf`.

## Task 1: Build a four-wheel robot (red chassis, red wheels)
Open `expt2_four_wheel_robot.sdf` and follow the model `vehicle_red`:
* **chassis link**: pose, `<inertial>` (mass and inertia of a 2.0 × 1.0 × 0.5 m box), `<visual>` (red material), `<collision>`.
* **four wheel links** (r = 0.4 m, width 0.2 m) at (±0.6, ±0.6) from the chassis, rolled by −π/2 so the cylinder axis lies along *y*.
* **four revolute joints** with the axis `0 1 0` expressed in the model frame.

Inertia formulas used (check them in your journal):
box I_xx = m(y² + z²)/12; cylinder about its axis I = ½ m r², across it I = m(3r² + h²)/12.

## Task 2: Move the robot with DiffDrive, from the terminal and the keyboard
```bash
ign gazebo expt2_four_wheel_robot.sdf          # press Play
# terminal 2:
ign topic -t "/cmd_vel" -m ignition.msgs.Twist -p "linear: {x: 0.5}, angular: {z: 0.05}"
ign topic -e -t /model/vehicle_red/odometry    # odometry published by DiffDrive
```
**Keyboard:** click inside the 3D view, then Up/Down = forward/back, Left/Right = rotate, Space = stop.
The KeyPublisher GUI plugin publishes key codes on `/keyboard/keypress`, and one TriggeredPublisher per key turns them into `Twist` messages on `/cmd_vel`.
Watch the raw key codes with `ign topic -e -t /keyboard/keypress`.

> With two `<left_joint>` and two `<right_joint>` entries, DiffDrive drives all four wheels (skid steering). The wheels slip sideways when the robot turns, so its odometry drifts more than a two-wheel robot's would.

## Task 3: C-shaped wall
`expt2_sensor_world.sdf` adds the static model `c_wall` (back wall at x = 7 m, side walls at y = ±3 m). Its open side faces the robot, so a robot driving straight ahead enters the "C".

## Task 4: Add and read the IMU
```bash
ign gazebo expt2_sensor_world.sdf               # press Play
ign topic -e -t /imu                            # orientation, angular_velocity, linear_acceleration
```
Drive with the keyboard and watch `angular_velocity.z` change when you rotate. At rest, `linear_acceleration.z` ≈ +9.8 m/s².

## Contact sensor (safety stop)
Each wall segment carries a contact sensor. The **TouchPlugin** publishes `true` on `/wall/touched` when `vehicle_red` touches the wall, and a TriggeredPublisher then sends a zero `Twist`. Drive into the wall with the keyboard: the robot stops.
```bash
ign topic -e -t /wall/touched
```

## Task 5: Lidar and obstacle avoidance
Read the raw scan: `ign topic -e -t /lidar` (640 ranges over ±80°).

**Run everything with one command (ROS 2 Humble):**
```bash
source /opt/ros/humble/setup.bash
ros2 launch expt2_bringup.launch.py
```
**Or step by step in three terminals:**
```bash
# T1
ign gazebo -r expt2_sensor_world.sdf
# T2
source /opt/ros/humble/setup.bash
ros2 run ros_gz_bridge parameter_bridge /lidar@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan \
     /imu@sensor_msgs/msg/Imu[ignition.msgs.IMU /cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist
# T3
source /opt/ros/humble/setup.bash
python3 expt2_lidar_avoider.py
```
Expected behaviour: the robot drives into the C. When the free distance ahead drops below 2 m, it turns on the spot towards the more open side, and it keeps doing this until it leaves through the opening.
Check the data in ROS 2 with `ros2 topic echo /lidar --once` and `ros2 topic hz /lidar`.

## Student tasks to record
1. Change the wheel colour (e.g. black) and the wheel radius to 0.3 m. Which other values must change: wheel z, `wheel_radius`, and what else?
2. Measure how far the robot travels in 10 s at `linear.x = 0.5` (odometry), and compare with the commanded distance.
3. Change `SAFE_DIST` in the avoider to 1.0 m and 3.0 m. Does the robot still escape the C? Explain.
4. Plot the lidar scan (polar plot) from one `ros2 topic echo /lidar --once` message.

## Viva questions
1. What is the difference between `<visual>` and `<collision>`? Why can they differ?
2. Why does a wheel link need `-1.5707` roll in its pose?
3. What do `wheel_separation` and `wheel_radius` do inside DiffDrive? Give the equations v = r(ω_R + ω_L)/2 and ω = r(ω_R − ω_L)/b.
4. Which world systems must be loaded for IMU, contact and lidar sensors to work?
5. What does `ros_gz_bridge` do? What do `[` and `]` mean in the bridge arguments?
6. Revolute vs continuous vs ball vs fixed joint: give an example of each on a mobile robot.

## Journal checklist (3 marks)
Aim · theory (links, joints, sensors, plugins, SDF structure) · annotated SDF excerpts · screenshots of each task ·
IMU and lidar terminal output · avoider behaviour description · reflection.
