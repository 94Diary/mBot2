"""Launch 1 to 5 coordinated mBot2 robots in a maze world."""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import world_profiles  # noqa: E402  (อยู่โฟลเดอร์เดียวกับ launch นี้)

# หุ่นตัวถัดไปออกช้ากว่าตัวก่อน 8 วินาที (ใช้ทั้งตอนเปิดซิมและตอนรีเซ็ต)
RELEASE_INTERVAL_S = 8.0


def robot_description(xacro_file, robot_name):
    """สร้าง URDF ของหุ่นหนึ่งตัว โดยใส่ topic prefix ของตัวเอง."""
    return ParameterValue(
        Command([
            'xacro ',
            xacro_file,
            ' robot_namespace:=/',
            robot_name,
        ]),
        value_type=str,
    )


def robot_actions(xacro_file, robot_name, x_position, y_position, yaw,
                  start_controllers, delay_seconds, world_name, goal_count=1,
                  start_leader=None):
    """คืน launch actions สำหรับ model, TF publisher, spawn และ controller."""
    description = robot_description(xacro_file, robot_name)
    # True only for the first robot in the row; unset = judged from the team map.
    leader_param = {} if start_leader is None else {'start_leader': bool(start_leader)}

    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            namespace=robot_name,
            output='screen',
            parameters=[{
                'robot_description': description,
                'use_sim_time': True,
            }],
            remappings=[
                ('/tf', 'tf'),
                ('/tf_static', 'tf_static'),
            ],
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            name=f'spawn_{robot_name}',
            output='screen',
            arguments=[
                '-topic',
                f'/{robot_name}/robot_description',
                '-name',
                robot_name,
                '-x',
                str(x_position),
                '-y',
                str(y_position),
                '-z',
                '0.06',
                '-Y',
                str(yaw),
            ],
        ),
        TimerAction(
            period=delay_seconds,
            condition=IfCondition(start_controllers),
            actions=[Node(
                package='mbot2_control',
                executable='maze_solver',
                name='maze_solver',
                namespace=robot_name,
                output='screen',
                output_format='{line}',
                parameters=[{
                    'use_sim_time': True,
                    'team_enabled': True,
                    'use_ground_truth': True,
                    'world_name': world_name,
                    'spawn_x': float(x_position),
                    'spawn_y': float(y_position),
                    'spawn_yaw': float(yaw),
                    'junction_color': 'black',  # junctions are plain lines; found by scanning
                    'goal_color': 'red',
                    'goal_count': int(goal_count),
                    **leader_param,
                }],
            )],
        ),
    ]


def bridge_arguments(robot_names, include_clock=False, world_name='mbot2_seed7_maze'):
    """สร้างรายการ bridge ครบทุก topic สำหรับ mBot2 ทุกตัว."""
    arguments = ([
        '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
        f'/world/{world_name}/dynamic_pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
        f'/world/{world_name}/set_pose@ros_gz_interfaces/srv/SetEntityPose',
    ] if include_clock else [])

    for robot_name in robot_names:
        prefix = f'/{robot_name}'
        arguments.extend([
            f'{prefix}/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            f'{prefix}/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            f'{prefix}/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
            f'{prefix}/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model',
            f'{prefix}/ultrasonic/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            f'{prefix}/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
            f'{prefix}/quad_rgb_1/image@sensor_msgs/msg/Image[ignition.msgs.Image',
            f'{prefix}/quad_rgb_2/image@sensor_msgs/msg/Image[ignition.msgs.Image',
            f'{prefix}/quad_rgb_3/image@sensor_msgs/msg/Image[ignition.msgs.Image',
            f'{prefix}/quad_rgb_4/image@sensor_msgs/msg/Image[ignition.msgs.Image',
        ])

    return arguments


def world_actions(context, start_controllers, headless):
    """สร้างส่วนที่ขึ้นกับสนาม หลังรู้ค่า world:= และ robot_count:= ตอนรันแล้ว."""
    pkg_share = get_package_share_directory('mbot2_description')
    xacro_file = os.path.join(pkg_share, 'urdf', 'mbot2.urdf.xacro')
    world = world_profiles.resolve(
        os.path.join(pkg_share, 'worlds'),
        LaunchConfiguration('world').perform(context),
    )
    world_file = world['file']
    spawns = world_profiles.spawns_for(
        world, LaunchConfiguration('robot_count').perform(context))
    goal_count = world_profiles.goal_count_for(
        world, LaunchConfiguration('goal_count').perform(context))

    def gazebo(args, condition):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': f'{args} {world_file}'}.items(),
            condition=condition,
        )

    actions = [
        gazebo('-r', UnlessCondition(headless)),
        gazebo('-s -r', IfCondition(headless)),
        Node(package='mbot2_control', executable='team_coordinator',
             name='maze_team_coordinator', output='screen',
             # use_sim_time: the post-goal shortcut window counts sim seconds.
             parameters=[{'junction_match_radius': world['junction_match_radius'],
                          'goal_count': goal_count,
                          'use_sim_time': True}],
             condition=IfCondition(start_controllers)),
    ]
    # Reset service for the sim: spawn table comes from the same `spawns`.
    actions.append(Node(
        package='mbot2_control', executable='sim_reset', name='sim_reset',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'world_name': world['gz_name'],
            'robot_names': [robot[0] for robot in spawns],
            'spawn_x': [float(robot[1]) for robot in spawns],
            'spawn_y': [float(robot[2]) for robot in spawns],
            'spawn_yaw': [float(robot[3]) for robot in spawns],
            'spawn_z': 0.06,
            'release_interval_s': RELEASE_INTERVAL_S,
        }],
        condition=IfCondition(start_controllers)))
    for index, robot in enumerate(spawns):
        # หุ่นตัวหน้าต้องเริ่มก่อน (กฎปล่อยออกจากจุดเริ่มทีละตัว)
        actions.extend(robot_actions(xacro_file, *robot, start_controllers,
                                     delay_seconds=index * RELEASE_INTERVAL_S,
                                     world_name=world['gz_name'],
                                     goal_count=goal_count,
                                     start_leader=(index == 0)))

    actions.append(Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        name='two_mbot2_bridge', output='screen',
        arguments=bridge_arguments([robot[0] for robot in spawns], include_clock=True,
                                   world_name=world['gz_name']),
    ))
    return actions


def generate_launch_description():
    """Create Gazebo, bridges, the coordinator and two/three robots."""
    start_controllers = LaunchConfiguration('start_controllers')
    headless = LaunchConfiguration('headless')
    pkg_share = get_package_share_directory('mbot2_description')

    return LaunchDescription([
        DeclareLaunchArgument(
            'start_controllers', default_value='true',
            description='Start the coordinator and maze solvers automatically.'),
        DeclareLaunchArgument(
            'robot_count', default_value='',
            description=f'Number of robots, 1 to {world_profiles.MAX_ROBOTS} '
                        '(empty = the number recommended for the world: '
                        'mbot2_seed7_maze 3, Map1_Walled 4, MapSwarm1 5, MapReal1 2).'),
        DeclareLaunchArgument(
            'headless', default_value='false',
            description='Run Gazebo server without the 3-D window.'),
        DeclareLaunchArgument(
            'world', default_value=world_profiles.DEFAULT_WORLD,
            description='World file name in mbot2_description/worlds without .sdf '
                        '(mbot2_seed7_maze = easy, Map1_Walled = medium, MapSwarm1 = hard, '
                        'MapReal1 = small map for the real robots).'),
        DeclareLaunchArgument(
            'goal_count', default_value='',
            description='Number of goals in the world (empty = from the world profile; '
                        'MapSwarm1 has 2). The team finds them all, then each robot goes '
                        'to its nearest goal.'),
        SetEnvironmentVariable('RCUTILS_CONSOLE_OUTPUT_FORMAT', '{severity} {name}: {message}'),
        SetEnvironmentVariable('SDF_PATH', os.path.join(pkg_share, 'worlds')),
        OpaqueFunction(function=world_actions,
                       args=[start_controllers, headless]),
    ])
