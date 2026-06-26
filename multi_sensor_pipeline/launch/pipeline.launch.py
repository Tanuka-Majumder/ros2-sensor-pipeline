from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_simulated_sensors = LaunchConfiguration("use_simulated_sensors")
    params_file = PathJoinSubstitution(
        [FindPackageShare("multi_sensor_pipeline"), "config", "pipeline_params.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_simulated_sensors",
                default_value="false",
                description="Start the synthetic camera, lidar, and imu publishers.",
            ),
            Node(
                package="multi_sensor_pipeline",
                executable="synthetic_sensor_publisher.py",
                name="synthetic_sensor_publisher",
                condition=IfCondition(use_simulated_sensors),
                output="screen",
            ),
            Node(
                package="multi_sensor_pipeline",
                executable="sensor_preprocessor_node",
                name="sensor_preprocessor_node",
                parameters=[params_file],
                output="screen",
            ),
            Node(
                package="multi_sensor_pipeline",
                executable="sensor_synchronizer_node.py",
                name="sensor_synchronizer_node",
                parameters=[params_file],
                output="screen",
            ),
            LifecycleNode(
                package="multi_sensor_pipeline",
                executable="sensor_lifecycle_monitor_node",
                name="sensor_lifecycle_monitor_node",
                parameters=[params_file],
                output="screen",
            ),
        ]
    )

