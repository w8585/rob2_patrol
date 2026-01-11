import launch
from launch.launch_description_sources import PythonLaunchDescriptionSource # 加载Python写的launch
from ament_index_python.packages import get_package_share_directory # 查找功能包路径
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
import os
def generate_launch_description():
    # 启动gazebo 文件 
    gaze_sim = get_package_share_directory('fishrot_description')
    gazebo_launch_dir = os.path.join(gaze_sim, 'launch', 'gazebo_sim.launch.py')
    include_gazebo_launch = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gazebo_launch_dir)
    )   
    print(gazebo_launch_dir)
    nav2_sim = get_package_share_directory('fishbot_navigation2')
    nav2_sim_dir = os.path.join(nav2_sim, 'launch', 'navigation2.launch.py')
    # print(nav2_sim_dir)
    include_nav2_launch = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_sim_dir)
    )
    delay_nav2 = launch.actions.TimerAction(
        period=10.0,
        actions=[
            include_nav2_launch
        ],
        cancel_on_shutdown=False
    )
    return launch.LaunchDescription([
        include_gazebo_launch,
        delay_nav2,
    ])