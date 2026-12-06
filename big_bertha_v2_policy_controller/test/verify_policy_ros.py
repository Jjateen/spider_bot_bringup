"""Run the controller against synthetic ROS inputs in an isolated domain."""
import os
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool

names = ['left_front_hip_yaw', 'left_rear_hip_yaw', 'right_front_hip_yaw',
         'right_rear_hip_yaw', 'left_front_hip_pitch', 'left_rear_hip_pitch',
         'right_front_hip_pitch', 'right_rear_hip_pitch', 'left_front_knee_pitch',
         'left_rear_knee_pitch', 'right_front_knee_pitch', 'right_rear_knee_pitch']
pos = [-.61, .63, -.51, .47, -.097, -.104, .098, .06, -.061, -.078, -.066, -.037]
os.environ['ROS_DOMAIN_ID'] = os.environ.get('BERTHA_TEST_DOMAIN', '84')
rclpy.init()
node = rclpy.create_node('v2_policy_smoke_check')
pubs = [node.create_publisher(t, n, 10) for t, n in [
    (Odometry, '/odom'), (Imu, '/imu'), (JointState, '/joint_states'),
    (Twist, '/cmd_vel'), (Bool, '/foot_contacts/front_right'),
    (Bool, '/foot_contacts/front_left'), (Bool, '/foot_contacts/rear_left'),
    (Bool, '/foot_contacts/rear_right')]]
received = []
sub = node.create_subscription(JointState, '/joint_commands', lambda m: received.append(m), 10)
proc = subprocess.Popen(['ros2', 'run', 'big_bertha_v2_policy_controller', 'policy_controller_node',
                         '--ros-args', '-p', 'use_sim_time:=false'], start_new_session=True)
try:
    no_contacts_until = time.monotonic() + 1.0
    while time.monotonic() < no_contacts_until:
        rclpy.spin_once(node, timeout_sec=0.05)
    assert not received, 'policy published without required input'
    end = time.monotonic() + 8
    while time.monotonic() < end and not received:
        odom = Odometry(); odom.child_frame_id = 'base_link'; odom.pose.pose.orientation.w = 1.0
        imu = Imu(); imu.orientation.w = 1.0
        joints = JointState(); joints.name = list(reversed(names)); joints.position = list(reversed(pos)); joints.velocity = [0.0]*12
        pressed = Bool(); pressed.data = True
        command = Twist(); command.linear.x = 0.12
        for pub, msg in zip(pubs, (odom, imu, joints, command, pressed, pressed, pressed, pressed)):
            pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.05)
    assert received, 'no policy commands received'
    assert received[-1].name == names and len(received[-1].position) == 12
    assert all(abs(v - p) <= .42001 for v, p in zip(received[-1].position, pos))
    assert any(abs(v - p) > 1e-4 for v, p in zip(received[-1].position, pos)), 'policy did not infer a movement'
    pause_until = time.monotonic() + 1.0
    while time.monotonic() < pause_until:
        rclpy.spin_once(node, timeout_sec=0.05)
    count = len(received)
    pause_until = time.monotonic() + .4
    while time.monotonic() < pause_until:
        rclpy.spin_once(node, timeout_sec=0.05)
    assert len(received) == count, 'policy kept publishing after input timeout'
    print('ONNX inference, named targets, input readiness and timeout checks passed', flush=True)
finally:
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
    proc.wait(timeout=5)
    node.destroy_node()
    rclpy.shutdown()
