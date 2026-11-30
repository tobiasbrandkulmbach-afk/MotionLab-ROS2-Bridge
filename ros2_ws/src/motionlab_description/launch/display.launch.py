"""Motion Lab in RViz: EM8000 with the Comau on top, and the EM1500.

    server:  ros2 launch motionlab_description display.launch.py rviz:=false   robot_state_publisher only (TF + descriptions)
    laptop:  ros2 launch motionlab_description display.launch.py rsp:=false    RViz only, models and TF come from the server
    alone:   ros2 launch motionlab_description display.launch.py gui:=true     everything local, sliders instead of the bridge

One robot_state_publisher per device, each in the namespace of its bridge topics:
    /motionlab/em8000  joints x y z roll pitch yaw  <- /motionlab/em8000/state
    /motionlab/em1500  joints x y z roll pitch yaw  <- /motionlab/em1500/state
    /motionlab/robot   joints a1 ... a6             <- /motionlab/robot/joint_states
With gui:=true they read <ns>/joint_states_gui instead, so the sliders never get mixed with the real plant.
The actuators of both platforms come from stewart_legs.py (markers on /motionlab/em8000/legs, /motionlab/em1500/legs),
it runs together with the robot_state_publishers.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

DEVICES = [  # namespace, urdf, bridge topic
    ("motionlab/em8000", "em8000.urdf.xacro", "/motionlab/em8000/state"),
    ("motionlab/em1500", "em1500.urdf.xacro", "/motionlab/em1500/state"),
    ("motionlab/robot", "comau_nj110.urdf.xacro", "/motionlab/robot/joint_states"),
]


def generate_launch_description():
    share = get_package_share_directory("motionlab_description")
    gui, rviz, rsp = LaunchConfiguration("gui"), LaunchConfiguration("rviz"), LaunchConfiguration("rsp")
    actions = [
        DeclareLaunchArgument("gui", default_value="false", description="sliders instead of the bridge"),
        DeclareLaunchArgument("rviz", default_value="true", description="start RViz"),
        DeclareLaunchArgument("rsp", default_value="true", description="start the robot_state_publishers"),
    ]
    for ns, urdf, topic in DEVICES:
        description = {"robot_description": ParameterValue(
            Command(["xacro ", os.path.join(share, "urdf", urdf)]), value_type=str)}
        gui_topic = f"/{ns}/joint_states_gui"
        joints = PythonExpression(["'", gui_topic, "' if '", gui, "' == 'true' else '", topic, "'"])
        actions.append(Node(package="robot_state_publisher", executable="robot_state_publisher",
                            name="state_publisher", namespace=ns, parameters=[description],
                            remappings=[("joint_states", joints)], condition=IfCondition(rsp)))
        actions.append(Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
                            name="sliders", namespace=ns, parameters=[description],
                            remappings=[("joint_states", gui_topic)], condition=IfCondition(gui)))
    legs = os.path.join(share, "config", "legs.yaml")
    for em in ("em8000", "em1500"):
        actions.append(Node(package="motionlab_description", executable="stewart_legs.py", name=f"{em}_legs",
                            namespace=f"motionlab/{em}", parameters=[legs], condition=IfCondition(rsp)))
    actions.append(Node(package="rviz2", executable="rviz2", name="rviz2",
                        arguments=["-d", os.path.join(share, "rviz", "motionlab.rviz")],
                        condition=IfCondition(rviz)))
    return LaunchDescription(actions)
