# Foot contact analysis

Launch the standard ROS 2 **rqt_plot** with these four Bool fields preloaded:

- `/foot_contacts/front_right/data`
- `/foot_contacts/front_left/data`
- `/foot_contacts/rear_left/data`
- `/foot_contacts/rear_right/data`

`1` means contact (switch pressed), and `0` means air. These are switch states,
not force measurements.

Build from the workspace root in a system ROS terminal (outside the Isaac
Python environment):

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths foot_contact_analysis --ignore-src -r -y
colcon build --packages-select foot_contact_analysis --symlink-install
source install/setup.bash
ros2 launch foot_contact_analysis contacts.launch.py
```

Start the simulator or hardware publisher **before launching the plot** so rqt
can discover the topic types and publisher QoS. If a topic was missing at
startup, add its full `/data` path using the topic field and **+** button, or
restart the launch after the publishers appear.

Use the same `ROS_DOMAIN_ID` and middleware configuration as the robot. rqt
runs with the system ROS Python and Qt packages; it does not need Isaac Python
or Isaac's bundled ROS bindings. A desktop display is required.

For a different topic namespace:

```bash
ros2 launch foot_contact_analysis contacts.launch.py topic_prefix:=/my_robot/foot_contacts
```

Use rqt's plot settings to adjust the visible time window and axis limits
(for example, Y from -0.1 to 1.1). The four traces share the same axes, so equal
states overlap. The Bool messages have no timestamps; rqt plots their wall-clock
receipt times. A stopped publisher stops adding samples; rqt does not calculate
staleness or contact duty percentages.

For live values and topic rates, open the standard rqt Topic Monitor:

```bash
ros2 run rqt_topic rqt_topic
```

Expand the four `/foot_contacts/*` topics and select their checkboxes to monitor
their values and rates. Both tools subscribe only and do not command the robot.
