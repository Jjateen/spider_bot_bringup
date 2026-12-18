"""Create Isaac's ROS graph after Isaac and the robot scene have started.

Enable isaacsim.ros2.bridge, isaacsim.sensors.physics and
isaacsim.sensors.physx at application startup. The graph publishes during
playback; it does not start or step physics.
"""


def create_ros_bridge(robot_prim_path, graph_path='/World/ROS2Bridge'):
    """Connect ROS telemetry and joint position commands once per stage."""
    # Isaac modules are available only after SimulationApp/AppLauncher starts.
    import omni.graph.core as og
    import omni.usd
    import usdrt

    stage = omni.usd.get_context().get_stage()
    if not stage or not stage.GetPrimAtPath(robot_prim_path).IsValid():
        raise ValueError(f'Robot prim does not exist: {robot_prim_path}')
    base_path = robot_prim_path.rstrip('/') + '/base_link'
    if not stage.GetPrimAtPath(base_path).IsValid():
        raise ValueError(f'Base link does not exist: {base_path}')
    imu_path = base_path + '/imu'
    lidar_path = base_path + '/lidar'
    for sensor_path in (imu_path, lidar_path):
        if not stage.GetPrimAtPath(sensor_path).IsValid():
            raise ValueError(f'Sensor prim does not exist: {sensor_path}')
    if stage.GetPrimAtPath(graph_path).IsValid():
        raise ValueError(f'Bridge graph already exists: {graph_path}')

    keys = og.Controller.Keys
    # Isaac's graph nodes communicate with ROS; no custom rclpy node is used.
    graph, _, _, _ = og.Controller.edit(
        {'graph_path': graph_path, 'evaluator_name': 'execution'},
        {
            keys.CREATE_NODES: [
                ('Tick', 'omni.graph.action.OnPlaybackTick'),
                ('Time', 'isaacsim.core.nodes.IsaacReadSimulationTime'),
                ('Clock', 'isaacsim.ros2.bridge.ROS2PublishClock'),
                # GPU physics joint data is copied by the runner to this native
                # generic publisher; the dedicated node uses CPU tensor buffers.
                ('JointStates', 'isaacsim.ros2.bridge.ROS2Publisher'),
                # Policy publishes named position targets on a separate topic.
                ('JointCommands', 'isaacsim.ros2.bridge.ROS2SubscribeJointState'),
                # One Boolean topic per physical foot switch (FR, FL, RL, RR).
                ('FootFR', 'isaacsim.ros2.bridge.ROS2Publisher'),
                ('FootFL', 'isaacsim.ros2.bridge.ROS2Publisher'),
                ('FootRL', 'isaacsim.ros2.bridge.ROS2Publisher'),
                ('FootRR', 'isaacsim.ros2.bridge.ROS2Publisher'),
                ('ComputeOdom', 'isaacsim.core.nodes.IsaacComputeOdometry'),
                ('Odom', 'isaacsim.ros2.bridge.ROS2PublishOdometry'),
                ('OdomTF', 'isaacsim.ros2.bridge.ROS2PublishRawTransformTree'),
                # Each sensor has a reader and a ROS message publisher.
                ('ReadImu', 'isaacsim.sensors.physics.IsaacReadIMU'),
                ('Imu', 'isaacsim.ros2.bridge.ROS2PublishImu'),
                ('ReadLidar', 'isaacsim.sensors.physx.IsaacReadLidarBeams'),
                ('Scan', 'isaacsim.ros2.bridge.ROS2PublishLaserScan'),
            ],
            keys.SET_VALUES: [
                ('Clock.inputs:topicName', '/clock'),
                ('JointStates.inputs:topicName', '/joint_states'),
                ('JointStates.inputs:messagePackage', 'sensor_msgs'),
                ('JointStates.inputs:messageName', 'JointState'),
                ('JointCommands.inputs:topicName', '/joint_commands'),
                *[(f'Foot{foot}.inputs:topicName', f'/foot_contacts/{name}')
                  for foot, name in [('FR', 'front_right'), ('FL', 'front_left'),
                                     ('RL', 'rear_left'), ('RR', 'rear_right')]],
                *[(f'Foot{foot}.inputs:messagePackage', 'std_msgs') for foot in ('FR', 'FL', 'RL', 'RR')],
                *[(f'Foot{foot}.inputs:messageName', 'Bool') for foot in ('FR', 'FL', 'RL', 'RR')],
                ('ComputeOdom.inputs:chassisPrim', [usdrt.Sdf.Path(base_path)]),
                ('Odom.inputs:topicName', '/odom'),
                ('Odom.inputs:odomFrameId', 'odom'),
                ('Odom.inputs:chassisFrameId', 'base_link'),
                # ComputeOdom's linearVelocity is already in the body frame;
                # projecting it again rotates the velocity twice during turns.
                ('Odom.inputs:publishRawVelocities', True),
                ('OdomTF.inputs:parentFrameId', 'odom'),
                ('OdomTF.inputs:childFrameId', 'base_link'),
                ('ReadImu.inputs:imuPrim', [usdrt.Sdf.Path(imu_path)]),
                ('Imu.inputs:topicName', '/imu'),
                ('Imu.inputs:frameId', 'imu_link'),
                ('ReadLidar.inputs:lidarPrim', [usdrt.Sdf.Path(lidar_path)]),
                ('Scan.inputs:topicName', '/scan'),
                ('Scan.inputs:frameId', 'lidar_link'),
            ],
            keys.CONNECT: [
                # Publish during playback, using simulation time for timestamps.
                ('Tick.outputs:tick', 'Clock.inputs:execIn'),
                ('Tick.outputs:tick', 'JointStates.inputs:execIn'),
                # The runner reads these outputs and applies the DCMotor model.
                ('Tick.outputs:tick', 'JointCommands.inputs:execIn'),
                *[('Tick.outputs:tick', f'Foot{foot}.inputs:execIn') for foot in ('FR', 'FL', 'RL', 'RR')],
                ('Tick.outputs:tick', 'ComputeOdom.inputs:execIn'),
                ('Time.outputs:simulationTime', 'Clock.inputs:timeStamp'),
                ('Time.outputs:simulationTime', 'Odom.inputs:timeStamp'),
                ('Time.outputs:simulationTime', 'OdomTF.inputs:timeStamp'),
                # Odometry uses measured simulation motion, not velocity commands.
                ('ComputeOdom.outputs:execOut', 'Odom.inputs:execIn'),
                ('ComputeOdom.outputs:position', 'Odom.inputs:position'),
                ('ComputeOdom.outputs:orientation', 'Odom.inputs:orientation'),
                ('ComputeOdom.outputs:linearVelocity', 'Odom.inputs:linearVelocity'),
                ('ComputeOdom.outputs:angularVelocity', 'Odom.inputs:angularVelocity'),
                ('ComputeOdom.outputs:execOut', 'OdomTF.inputs:execIn'),
                ('ComputeOdom.outputs:position', 'OdomTF.inputs:translation'),
                ('ComputeOdom.outputs:orientation', 'OdomTF.inputs:rotation'),
                # Read the IMU first; publish only when a sensor reading exists.
                ('Tick.outputs:tick', 'ReadImu.inputs:execIn'),
                ('ReadImu.outputs:execOut', 'Imu.inputs:execIn'),
                ('ReadImu.outputs:angVel', 'Imu.inputs:angularVelocity'),
                ('ReadImu.outputs:linAcc', 'Imu.inputs:linearAcceleration'),
                ('ReadImu.outputs:orientation', 'Imu.inputs:orientation'),
                ('ReadImu.outputs:sensorTime', 'Imu.inputs:timeStamp'),
                # The PhysX raycast reader provides the scan geometry and ranges.
                ('Tick.outputs:tick', 'ReadLidar.inputs:execIn'),
                ('ReadLidar.outputs:execOut', 'Scan.inputs:execIn'),
                ('Time.outputs:simulationTime', 'Scan.inputs:timeStamp'),
                ('ReadLidar.outputs:azimuthRange', 'Scan.inputs:azimuthRange'),
                ('ReadLidar.outputs:depthRange', 'Scan.inputs:depthRange'),
                ('ReadLidar.outputs:horizontalFov', 'Scan.inputs:horizontalFov'),
                ('ReadLidar.outputs:horizontalResolution', 'Scan.inputs:horizontalResolution'),
                ('ReadLidar.outputs:intensitiesData', 'Scan.inputs:intensitiesData'),
                ('ReadLidar.outputs:linearDepthData', 'Scan.inputs:linearDepthData'),
                ('ReadLidar.outputs:numCols', 'Scan.inputs:numCols'),
                ('ReadLidar.outputs:numRows', 'Scan.inputs:numRows'),
                ('ReadLidar.outputs:rotationRate', 'Scan.inputs:rotationRate'),
            ],
        },
    )
    # robot_state_publisher and static sensor transforms own all other TF links.
    # The separate policy node owns /cmd_vel and publishes /joint_commands.
    return graph


def write_joint_states(names, positions, velocities, efforts, sim_time, graph_path='/World/ROS2Bridge'):
    """Copy GPU articulation state into Isaac's generic ROS publisher."""
    import omni.graph.core as og

    prefix = graph_path.rstrip('/') + '/JointStates.inputs:'
    seconds = int(sim_time)
    values = {
        'name': list(names), 'position': list(positions), 'velocity': list(velocities),
        'effort': list(efforts), 'header:stamp:sec': seconds,
        'header:stamp:nanosec': int((sim_time - seconds) * 1_000_000_000),
    }
    for name, value in values.items():
        attr = og.Controller.attribute(prefix + name)
        if not attr.is_valid():
            raise RuntimeError(f'Isaac joint-state publisher input missing: {name}')
        og.Controller.set(attr, value)


def write_foot_switches(states, graph_path='/World/ROS2Bridge'):
    """Set four Boolean switch states in FR, FL, RL, RR order."""
    import omni.graph.core as og

    if len(states) != 4:
        raise ValueError('Expected four foot switch states')
    for foot, state in zip(('FR', 'FL', 'RL', 'RR'), states):
        attribute = og.Controller.attribute(graph_path.rstrip('/') + f'/Foot{foot}.inputs:data')
        if not attribute.is_valid():
            raise RuntimeError(f'Isaac ROS foot switch publisher {foot} data port was not created')
        og.Controller.set(attribute, bool(state))


def read_joint_commands(graph_path='/World/ROS2Bridge'):
    """Read latest target and its ROS timestamp, plus current simulation time."""
    import omni.graph.core as og

    node = graph_path.rstrip('/') + '/JointCommands.outputs:'
    names = og.Controller.get(og.Controller.attribute(node + 'jointNames'))
    positions = og.Controller.get(og.Controller.attribute(node + 'positionCommand'))
    stamp = og.Controller.get(og.Controller.attribute(node + 'timeStamp'))
    sim_time = og.Controller.get(og.Controller.attribute(
        graph_path.rstrip('/') + '/Time.outputs:simulationTime'))
    return list(names), list(positions), float(stamp), float(sim_time)
