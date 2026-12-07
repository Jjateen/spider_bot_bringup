# Navigation configuration

Add EKF, SLAM, localization, and Nav2 parameters after flat-ground locomotion
and ROS sensor validation. Reuse existing settings only after checking v2
geometry, lidar mounting, command limits, and TF ownership. Configure all
consumers to use simulation time. Ground-truth odometry is the first baseline;
switch odom-to-base TF ownership when adding an EKF.
