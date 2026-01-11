import launch
import launch_ros
import os
from ament_index_python.packages import get_package_share_directory # 读取目录
from launch_ros.parameter_descriptions import ParameterValue
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():

    # 获取目标目录路径
    urdf_log = get_package_share_directory('fishrot_description')
    urdf_path = os.path.join(urdf_log,'urdf','fishbot/fishbot.urdf.xacro')

    defalut_gazebo_world_oath = os.path.join(urdf_log,'world','custom_room_large.world')

    # defalut_riviz2_config = os.path.join(urdf_log,'config','display_model.rviz')
    # 声明参数 可改
    action_declare_arg_mode_path = launch.actions.DeclareLaunchArgument(
        name='model',default_value=str(urdf_path),description='加载的文件路径'
    )
    
    # ros2 run robot_state_publisher robot_state_publisher 
    # --ros-args --param robot_description:=$(ros2 param get /robot_description robot_description)
    # ros2 launch slam_toolbox online_async_launch.py use_sim_time:=True

    # ros2 param set /robot_description robot_description "$(cat my_robot.urdf)"

    # 通过路径 回去内容 并转换为对象
    # substitutions_result = launch.substitutions.Command(['cat ',
    #                         launch.substitutions.LaunchConfiguration('model')])

    substitutions_result = launch.substitutions.Command(['xacro ',
                            launch.substitutions.LaunchConfiguration('model')])
    ros_description_value = ParameterValue(substitutions_result, value_type=str)



    action_robot_state_publisher = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description':ros_description_value
        }]
    ) # parameters 传入节点参数 arguments则是命令的参数

    # action_joint_state_publisher = launch_ros.actions.Node(
    #     package='joint_state_publisher',
    #     executable='joint_state_publisher',
    # )

    # rviz2_action = launch_ros.actions.Node(
    #     package='rviz2',
    #     executable='rviz2',
    #     arguments=['-d',defalut_riviz2_config],
    # )

    action_launch_node = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [get_package_share_directory('gazebo_ros'),'/launch','/gazebo.launch.py']
        ),
        launch_arguments=[('world',defalut_gazebo_world_oath),('verbose','true')]
    )
    # state_pulisher + spawn_entity 话题订阅
    action_spawn_entity = launch_ros.actions.Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic','/robot_description','-entity','fishbot'
        ]
    )
    # gazebo 启动后执行
    action_load_joint_state = launch.actions.ExecuteProcess(
        cmd=['ros2','control','load_controller',
             '--set-state','active','fishbot_joint_state_broadcaster'],
        output='screen',
    )
    # action_load_effor_cont = launch.actions.ExecuteProcess(
    #     cmd=['ros2','control','load_controller','fishbot_effort_controller',
    #          '--set-state','start'],
    #     output='screen',
    # )

    action_load_differ_cont = launch.actions.ExecuteProcess(
        cmd=['ros2','control','load_controller',
             '--set-state','active','fishbot_diff_drive_controller'],
        output='screen',
    )

    return launch.LaunchDescription([
        action_declare_arg_mode_path,
        action_robot_state_publisher,
        action_launch_node,
        action_spawn_entity,
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=action_spawn_entity,
                on_exit=[action_load_joint_state],
            )
        ),
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=action_load_joint_state,
                on_exit=[action_load_differ_cont],
            )
        ),
    ])