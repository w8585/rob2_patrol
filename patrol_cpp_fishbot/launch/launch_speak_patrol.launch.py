import launch
import launch.actions
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch.event_handlers import OnProcessStart
import os
def generate_launch_description():
    speak_server_launch = launch_ros.actions.Node(
        package='patrol_cpp_fishbot',
        executable='speak_server',
        output='screen',
    )

    patrol_cpp_dir = get_package_share_directory('patrol_cpp_fishbot')
    patrol_config_path = os.path.join(patrol_cpp_dir, 'config', 'patrol_fishbot.yaml')
    patrol_launch = launch_ros.actions.Node(
        package='patrol_cpp_fishbot',
        executable='patrol_cpp_fishbot',
        output='screen',
        arguments=['--ros-args','--params-file', patrol_config_path]
    )

    return launch.LaunchDescription([
        speak_server_launch,
        launch.actions.RegisterEventHandler(
            event_handler=OnProcessStart(
                target_action=speak_server_launch,
                on_start=[patrol_launch]
            )
        ),
    ])