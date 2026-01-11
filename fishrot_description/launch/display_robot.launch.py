import launch
import launch_ros
import os
from ament_index_python.packages import get_package_share_directory # 读取目录
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():

    # 获取目标目录路径
    urdf_log = get_package_share_directory('fishrot_description')
    urdf_path = os.path.join(urdf_log,'urdf','first_robot.urdf')
    urdf_path1 = os.path.join(urdf_log,'urdf','first_robot.xacro')

    defalut_riviz2_config = os.path.join(urdf_log,'config','display_model.rviz')
    # 声明参数 可改
    action_declare_arg_mode_path = launch.actions.DeclareLaunchArgument(
        name='model',default_value=str(urdf_path),description='加载的文件路径'
    )
    
    # ros2 run robot_state_publisher robot_state_publisher 
    # --ros-args --param robot_description:=$(ros2 param get /robot_description robot_description)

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

    action_joint_state_publisher = launch_ros.actions.Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
    )

    rviz2_action = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d',defalut_riviz2_config],
    )

    return launch.LaunchDescription([
        action_declare_arg_mode_path,
        action_robot_state_publisher,
        action_joint_state_publisher,
        rviz2_action
    ])