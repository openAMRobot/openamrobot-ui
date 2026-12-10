from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time", default="true")

    ui_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("openamr_ui_package"), "launch", "new_ui_launch.py"]
            )
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "bridge_address": LaunchConfiguration("bridge_address"),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument("bridge_address", default_value="127.0.0.1",
                              description="rosbridge bind address"),
        ui_launch,
    ])
