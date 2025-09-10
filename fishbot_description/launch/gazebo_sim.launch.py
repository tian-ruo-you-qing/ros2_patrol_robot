import launch
import launch.event_handlers
import launch.launch_description_sources
import launch_ros
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # 获取功能包的share路径
    urdf_package_path = get_package_share_directory('fishbot_description')
    default_xacro_path = os.path.join(urdf_package_path, 'urdf', 'fishbot/fishbot.urdf.xacro')
    # 推荐写法：使用os.path.join拼接路径片段
    # default_rviz_config_path = os.path.join(urdf_package_path, 'config', 'display_robot_model.rviz')  
    default_gazebo_world_path = os.path.join(urdf_package_path, 'world', 'custom_room.world')   
    # 为 Launch 声明参数
    action_declare_arg_mode_path = launch.actions.DeclareLaunchArgument(
        name='model', default_value=str(default_xacro_path),
        description='URDF 的绝对路径')
    # 通过文件路径，获取内容，转换成数值对象，传入robot_state_publisher
    robot_description = launch_ros.parameter_descriptions.ParameterValue(
        launch.substitutions.Command(
            # ['cat ', launch.substitutions.LaunchConfiguration('model')]),
            ['xacro ', launch.substitutions.LaunchConfiguration('model')]),
        value_type=str)
    # 状态发布节点
    robot_state_publisher_node = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}]
    )
    action_launch_agzebo = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(
            [get_package_share_directory('gazebo_ros'),'/launch','/gazebo.launch.py']
        ),
        launch_arguments=[('world',default_gazebo_world_path),('verbose','true')]
    )
    
    action_spwan_entity=launch_ros.actions.Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic','/robot_description','-entity','fishbot']
    )

    # 加载并激活 fishbot_joint_state_broadcaster 控制器
    action_load_joint_state_controller = launch.actions.ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller', '--set-state', 'active',
            'fishbot_joint_state_broadcaster'],
        output='screen'
    ) 

    # 加载并激活 fishbot_effort_controller 控制器
    action_load_effort_controller = launch.actions.ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller','--set-state', 'active','fishbot_effort_controller'], 
        output='screen')

    action_load_diff_driver_controller = launch.actions.ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller', '--set-state', 'active','fishbot_diff_drive_controller'], 
        output='screen')

    return launch.LaunchDescription([
        action_declare_arg_mode_path,
        # joint_state_publisher_node,
        robot_state_publisher_node,
        action_launch_agzebo,
        action_spwan_entity,
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action= action_spwan_entity,
                on_exit= [action_load_joint_state_controller],
            )
        ), 
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action= action_load_joint_state_controller,
                on_exit= [action_load_diff_driver_controller],
            )
        ),  
    ])
