"""启动能力服务端和上层行为树，供实车与仿真共用。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    namespace = LaunchConfiguration("namespace")
    use_sim_time = ParameterValue(
        LaunchConfiguration("use_sim_time"), value_type=bool
    )
    bt_xml_file = ParameterValue(
        LaunchConfiguration("bt_xml_file"), value_type=str
    )

    # 两个服务端都在收到各自的 Goal 后才发布控制指令。
    servers = [
        Node(
            package="behavior_manager",
            executable="chassis_spin_server",
            name="chassis_spin_server",
            namespace=namespace,
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
        ),
        Node(
            package="behavior_manager",
            executable="gimbal_scan_server",
            name="gimbal_scan_server",
            namespace=namespace,
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "gimbal_controller_state_topic": ParameterValue(
                    LaunchConfiguration("gimbal_controller_state_topic"), value_type=str
                ),
            }],
            remappings=[
                ("serial/gimbal_joint_state", LaunchConfiguration("gimbal_feedback_topic")),
            ],
        ),
    ]

    bt_node = Node(
        package="behavior_manager",
        executable="behavior_manager_node",
        name="behavior_manager",
        namespace=namespace,
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "bt_xml_file": bt_xml_file,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "namespace",
            default_value="",
            description="Namespace shared by the robot, servers and BT executor",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use the simulation clock",
        ),
        DeclareLaunchArgument(
            "bt_xml_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("behavior_manager"),
                "behavior_trees",
                "test",
                "spin_test.xml",
            ]),
            description="Behavior tree XML file to execute",
        ),
        DeclareLaunchArgument(
            "gimbal_feedback_topic",
            default_value="serial/gimbal_joint_state",
            description="JointState topic with gimbal yaw and pitch",
        ),
        DeclareLaunchArgument(
            "gimbal_controller_state_topic",
            default_value="",
            description="Gazebo IMU feedback topic, empty for joint angle control",
        ),
        *servers,
        bt_node,
    ])
