# Big Bertha v2 Isaac Sim bringup

This launch starts Isaac Sim and the static sensor frames. Run the robot
description, policy controller and keyboard teleop separately. Isaac publishes
measured joint states; robot_state_publisher publishes the description and robot link transforms.

Build and source the workspace in each terminal:

```bash
source /opt/ros/humble/setup.bash
cd /home/jayesh/Projects/spider_bot_bringup
colcon build --packages-select big_bertha_v2_description big_bertha_v2_policy_controller big_bertha_v2_sim_bringup
source install/setup.bash
```

Start keyboard teleop in one terminal:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.12 -p turn:=0.4
```

In another sourced terminal start the robot and Isaac GUI:

```bash
ros2 launch big_bertha_v2_sim_bringup bringup.launch.py
```

In a third sourced terminal start the policy controller:

```bash
ros2 launch big_bertha_v2_policy_controller policy_controller.launch.py
```

In another sourced terminal start the robot description and state publisher:

```bash
ros2 launch big_bertha_v2_description rsp.launch.py use_sim_time:=true publish_jsp:=false
```

Bringup does not need the policy at startup. Until the policy publishes joint
commands, the simulated motors hold the configured standing pose. Keyboard
commands do not move the robot until the policy is running.
While no valid joint commands are arriving, the motors use the configured
`standing_damping` to reduce standing jitter. They switch back to the training
motor damping as soon as valid commands arrive.

Focus the keyboard terminal. `i` moves forward, `,` moves backwards, `j` and
`l` turn, and `k` stops. Hold a key to repeat it. A stale command is set to zero
after 0.5 seconds of simulation time. Velocity commands are limited to the
training ranges in the policy configuration.

The simulation launch works without the state publisher; start it separately for
the robot description and link transforms. Do not start a separate
joint_state_publisher: Isaac publishes the actual
12 joint positions and velocities on `/joint_states`.
`headless:=true` disables the GUI. The default physics device is `cuda:0`,
matching training; CPU physics is available for diagnostics but produces a
different gait. `diagnostics:=true` logs joint targets and measured motion.

The command and feedback paths are:

```text
teleop /cmd_vel -> policy controller -> /joint_commands -> Isaac DC motors
Isaac -> /joint_states, /odom, /imu, four /foot_contacts/* -> policy controller
Isaac -> /clock, /scan, /tf; robot_state_publisher -> robot link transforms
```

`/joint_commands` contains named joint position targets. The runner applies the
training DC motor model to those targets at the physics rate. Robot and floor
friction, motor gains, timing and default pose are in `config/simulation.yaml`.
The 10 m by 10 m indoor maze is generated locally by `simulation/world.py`.
It has a clear starting area, 1.6 m wall openings and a green floor marker at
the far corner. The marker is visual only; no navigation goal is published.

The four `/foot_contacts/{front_right,front_left,rear_left,rear_right}` topics
are `std_msgs/msg/Bool`: true while the corresponding simulated button is
pressed. For each contact within 2 cm of the actuator centre, the bridge
projects PhysX normal and friction forces onto the button press axis, rotates
that axis with the lower leg, and sums the components. The switch is active
at 0.98 N. The centre, axis, region and threshold are in
`config/simulation.yaml`; the region and threshold are provisional and must
be calibrated against the physical switch and the sole's load transfer.


The lower-leg collision geometry starts from the detailed assembly STL and is
converted to convex pieces for moving-body collision. Convex decomposition is
an approximation and may require substantial GPU memory and startup time.
Training must use the same converted collision geometry and switch parameters;
the previous exported policy was trained with different contact observations.

The IMU frame is 0.082599263 m above `base_link`, with matching axes. The LiDAR
frame is 0.146419 m above it, rotated 180 degrees about Z; its small positive
vertical field of view produces a single horizontal scan. Mounts and static
sensor frames are configured in `simulation.yaml` and
`launch/sensor_frames.launch.py`. Odometry publishes `odom -> base_link`.

For an isolated headless keyboard-to-robot check, source the workspace and run:

```bash
python3 big_bertha_v2_sim_bringup/test/verify_teleop.py
```

It uses ROS domain 83 by default, runs the actual keyboard node, checks topic
traffic and movement, and writes its bringup log to `/tmp/big_bertha_v2_teleop_check.log`.
Set `BERTHA_TEST_DOMAIN` if that domain is already in use. The separate scene
builder can export a USD for inspection; see `simulation/scene.py --help`.
