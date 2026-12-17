"""ROS 1 (rospy) and ROS 2 (rclpy or native) transports.

Simulation and HIL carry JSON on std_msgs/String. Physical sessions use
typed device messages and share the same ROS endpoint lifecycle. Importing
this package never requires an installed ROS distribution.
"""
