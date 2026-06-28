from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("quest_ip", default_value="10.157.71.173"),
        DeclareLaunchArgument("button_port", default_value="8095"),
        DeclareLaunchArgument("right_hand_port", default_value="8087"),
        DeclareLaunchArgument("left_hand_port", default_value="8110"),
        DeclareLaunchArgument("right_namespace", default_value=""),
        DeclareLaunchArgument("left_namespace", default_value=""),
        DeclareLaunchArgument("use_filter", default_value="true"),
        DeclareLaunchArgument("pos_scale", default_value="0.3"),
        DeclareLaunchArgument("rot_scale", default_value="1.0"),
        DeclareLaunchArgument("max_step_pos", default_value="0.10"),
        DeclareLaunchArgument("enable_right", default_value="true"),
        DeclareLaunchArgument("enable_left", default_value="false"),
        DeclareLaunchArgument("relative_mode", default_value="true"),
        DeclareLaunchArgument("deadman_trigger", default_value="true"),
        DeclareLaunchArgument("use_ik", default_value="false"),
        DeclareLaunchArgument("enable_pose_following", default_value="true"),
        DeclareLaunchArgument("soft_hand_enabled", default_value="true"),
        DeclareLaunchArgument("soft_hand_hand_id", default_value="-1"),
        DeclareLaunchArgument("soft_hand_side", default_value="right"),
        DeclareLaunchArgument("soft_hand_cmd_topic", default_value="control/soft_hand_cmd"),
        DeclareLaunchArgument("soft_hand_deflate_servos", default_value="[30, 30]"),
        DeclareLaunchArgument("soft_hand_right_gesture", default_value="grasp1"),
        DeclareLaunchArgument("soft_hand_left_gesture", default_value="grasp1_left"),

        Node(
            package="nero_vr_teleop",
            executable="vr_teleop",
            name="nero_dual_vr_teleop",
            output="screen",
            parameters=[{
                "quest_ip": LaunchConfiguration("quest_ip"),
                "button_port": LaunchConfiguration("button_port"),
                "right_hand_port": LaunchConfiguration("right_hand_port"),
                "left_hand_port": LaunchConfiguration("left_hand_port"),
                "right_namespace": LaunchConfiguration("right_namespace"),
                "left_namespace": LaunchConfiguration("left_namespace"),
                "use_filter": LaunchConfiguration("use_filter"),
                "pos_scale": LaunchConfiguration("pos_scale"),
                "rot_scale": LaunchConfiguration("rot_scale"),
                "max_step_pos": LaunchConfiguration("max_step_pos"),
                "enable_right": LaunchConfiguration("enable_right"),
                "enable_left": LaunchConfiguration("enable_left"),
                "relative_mode": LaunchConfiguration("relative_mode"),
                "deadman_trigger": LaunchConfiguration("deadman_trigger"),
                "use_ik": LaunchConfiguration("use_ik"),
                "enable_pose_following": LaunchConfiguration("enable_pose_following"),
                "soft_hand_enabled": LaunchConfiguration("soft_hand_enabled"),
                "soft_hand_hand_id": LaunchConfiguration("soft_hand_hand_id"),
                "soft_hand_side": LaunchConfiguration("soft_hand_side"),
                "soft_hand_cmd_topic": LaunchConfiguration("soft_hand_cmd_topic"),
                "soft_hand_deflate_servos": LaunchConfiguration("soft_hand_deflate_servos"),
                "soft_hand_right_gesture": LaunchConfiguration("soft_hand_right_gesture"),
                "soft_hand_left_gesture": LaunchConfiguration("soft_hand_left_gesture"),
            }],
        ),
    ])
