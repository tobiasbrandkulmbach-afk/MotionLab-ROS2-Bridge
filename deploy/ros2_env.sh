# /etc/profile.d/motionlab-ros2.sh: ROS 2 Jazzy environment of the motionlabserver
source /opt/ros/jazzy/setup.bash
[ -f /opt/motionlab-ros2/ws/install/setup.bash ] && source /opt/motionlab-ros2/ws/install/setup.bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/opt/motionlab-ros2/fastdds_motionlab.xml

