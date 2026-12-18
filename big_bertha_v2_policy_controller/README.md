# Big Bertha v2 policy controller

The C++ ROS 2 node loads its packaged ONNX policy with ONNX Runtime and runs
inference on simulation time at 50 Hz. The model's normalization is embedded.
The 56 inputs are body linear and angular velocity, projected gravity, command,
12 joint positions, 12 velocities, 12 previous actions, four gait-clock values,
and four foot switches. It clips actions to [-1, 1], scales by 0.42, adds the
training default pose and publishes named joint position targets.

The node waits for fresh `/odom`, `/imu`, `/joint_states`, and four Boolean
switch topics `/foot_contacts/front_right`, `/foot_contacts/front_left`,
`/foot_contacts/rear_left`, `/foot_contacts/rear_right` before publishing
`/joint_commands`. Each topic is `std_msgs/msg/Bool`: true means pressed.
The controller encodes these states as 1.0 or 0.0 for the neural network.
Simulation provides localized sensors at the modeled switch positions; real
hardware should publish its actual switch states. The simulation detects contacts near each modeled switch; its sensing radius is configurable.
`/cmd_vel` supplies body forward/lateral velocity
and yaw rate; a missing or stale command becomes zero. ROS simulation time is
enabled in the supplied configuration. Start this node separately from simulation bringup.

For a model trained in Isaac Lab with `env.use_foot_switches=false`, start the
controller with `use_foot_switches:=false`. This startup parameter keeps the
last four ONNX inputs at zero and skips the switch-topic freshness check.
Odometry, IMU, and joint state must still be fresh. The default is `true`.

```sh
ros2 run big_bertha_v2_policy_controller policy_controller_node --ros-args \
  -p model_path:=/absolute/path/to/policy.onnx -p use_foot_switches:=false
```

The model is copied from `big_bertha_v2_sim_bringup/assets/policies/policy.onnx`
and has SHA-256 `5c75b2126f24f3584a9601f0d289de4f3c4604b78a41f9e692f6efbf4f79350f`.
The joint ordering is recorded in the training run's gait data.

Build with `colcon build --packages-select big_bertha_v2_policy_controller`.
ONNX Runtime is looked up in the workspace `.onnxruntime` directory; override
with `--cmake-args -DONNXRUNTIME_ROOT=/path/to/onnxruntime` when needed. After
sourcing the workspace, run `ros2 launch big_bertha_v2_policy_controller
policy_controller.launch.py`. Start it separately from the v2 simulation bringup.
