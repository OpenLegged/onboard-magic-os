# One complete frame. Stamp each transmission with current ROS time.
std_msgs/Header header
# SDK motor labels, unique. All arrays follow this order in motor coordinates.
string[] name
float64[] position  # rad
float64[] velocity  # rad/s
float64[] effort    # feedforward Nm
float64[] kp        # Nm/rad
float64[] kd        # Nm/(rad/s)
