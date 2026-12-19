# ROS strana simulacie: popis robota, relay lidaru, RViz, ovladanie cez rqt
# a volitelne Nav2 + slam_toolbox. Spusta ho ../../../run.sh, ked Isaac
# publikuje /clock. Rucne:
#   ros2 launch robocup_sim robocup.launch.py [nav:=true planner:=teb|dwb|tr] [predictor:=true]
#                                             [follow:=true | escort:=true escort_goal:=x,y,yaw]
# lio:=true: odom -> base_link pocita Super-LIO (Hesai + IMU, workspace ~/lio_ws), map -> odom
# slam_toolbox a Nav2 ma ciele v map. Isaac musi bezat s --lio, inak TF publikuju dvaja.
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            LogInfo, RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import (IfCondition, LaunchConfigurationEquals,
                               LaunchConfigurationNotEquals)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch.events import matches_action
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    pkg = get_package_share_directory('robocup_sim')
    model = PathJoinSubstitution([
        get_package_share_directory('robocup_description'), 'urdf',
        PythonExpression(["'robot_v2.urdf.xacro' if '", LaunchConfiguration('model'),
                          "' == 'v2' else 'robot.urdf.xacro'"])])
    use_sim_time = {'use_sim_time': True}

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen',
        # str: bez toho launch skusa vystup xacro parsovat ako YAML a padne, ak URDF
        # obsahuje napr. dvojbodku s medzerou v komentari
        parameters=[{'robot_description': ParameterValue(Command(['xacro ', model]), value_type=str),
                     'use_sim_time': True}],
    )
    # /scan pre Nav2 a slam_toolbox: v1 z 2D lidaru, v2 rez point cloudu Hesai XT16
    scan_relay = Node(
        package='robocup_sim', executable='scan_no_hit_to_inf.py', output='screen',
        parameters=[use_sim_time],
        remappings=[('scan_in', '/scan_raw'), ('scan_out', '/scan')],
        condition=LaunchConfigurationEquals('model', 'v1'),
    )
    hesai_deskew = Node(
        package='robocup_sim', executable='hesai_deskew.py', name='hesai_deskew',
        output='screen', parameters=[use_sim_time],
        remappings=[('points_in', '/hesai/points_raw'), ('points_out', '/hesai/points')],
        condition=LaunchConfigurationNotEquals('model', 'v1'),
    )
    # Hesai je 0.44 m nad zemou: body od 5 cm nad zemou po 5 cm nad Hesaiom
    hesai_to_scan = Node(
        package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
        name='hesai_to_scan', output='screen',
        parameters=[{'use_sim_time': True, 'target_frame': 'hesai_frame',
                     'min_height': -0.39, 'max_height': 0.05,
                     'angle_min': -math.pi, 'angle_max': math.pi,
                     'angle_increment': math.radians(0.18), 'scan_time': 0.1,
                     'range_min': 0.1, 'range_max': 120.0, 'use_inf': True,
                     'transform_tolerance': 0.1}],
        remappings=[('cloud_in', '/hesai/points'), ('scan', '/scan')],
        condition=LaunchConfigurationNotEquals('model', 'v1'),
    )
    lio = IfCondition(LaunchConfiguration('lio'))
    hesai_lio_points = Node(
        package='robocup_sim', executable='hesai_lio_points.py', name='hesai_lio_points',
        output='screen', parameters=[use_sim_time],
        remappings=[('points_in', '/hesai/points_raw'), ('points_out', '/hesai/points_lio')],
        condition=lio,
    )
    super_lio = Node(
        package='super_lio', executable='super_lio_node', name='super_lio', output='screen',
        parameters=[os.path.join(pkg, 'config', 'lio', 'hesai_sim.yaml'), use_sim_time],
        # jeho TF world -> imu nepatri do stromu robota
        remappings=[('/tf', '/lio/tf')],
        condition=lio,
    )
    lio_odom = Node(
        package='robocup_sim', executable='lio_odom.py', name='lio_odom', output='screen',
        parameters=[use_sim_time, {'imu_frame': 'livox_frame',
                                   'initial_pose_topic': '/ground_truth/odom'}],
        condition=lio,
    )
    goal_frame = PythonExpression(["'map' if '", LaunchConfiguration('lio'), "' == 'true' else 'odom'"])
    rviz = Node(
        package='rviz2', executable='rviz2', output='screen',
        arguments=['-d', os.path.join(pkg, 'config', 'robocup.rviz'), '-f', goal_frame],
        parameters=[use_sim_time],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )
    steering = Node(
        package='rqt_robot_steering', executable='rqt_robot_steering', output='screen',
        parameters=[{'default_topic': '/cmd_vel'}],
        additional_env={'XDG_CONFIG_HOME': os.path.expanduser('~/.config/robocup_ws')},
        condition=IfCondition(LaunchConfiguration('steering')),
    )

    nav = LaunchConfiguration('nav')
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'nav2.launch.py')),
        launch_arguments={'planner': LaunchConfiguration('planner'),
                          'map': LaunchConfiguration('lio'),
                          'cmd_vel_out': '/cmd_vel'}.items(),
        condition=IfCondition(nav),
    )
    # slam_toolbox je od Jazzy lifecycle node: po starte ho treba nakonfigurovat
    # a aktivovat, inak zostane unconfigured a nepublikuje /map ani map->odom
    slam_condition = IfCondition(PythonExpression(
        ["'", nav, "' == 'true' and 'true' in ('", LaunchConfiguration('slam'), "', '",
         LaunchConfiguration('lio'), "')"]))
    slam = LifecycleNode(
        package='slam_toolbox', executable='async_slam_toolbox_node',
        name='slam_toolbox', namespace='', output='screen',
        # s LIO druhy subor prepise nastavenie parovania skenov, inak je to ten isty este raz
        parameters=[os.path.join(pkg, 'config', 'slam', 'slam_toolbox.yaml'),
                    PathJoinSubstitution([pkg, 'config', 'slam', PythonExpression(
                        ["'slam_toolbox_lio.yaml' if '", LaunchConfiguration('lio'),
                         "' == 'true' else 'slam_toolbox.yaml'"])]), use_sim_time],
        condition=slam_condition,
    )
    slam_configure = EmitEvent(
        event=ChangeState(lifecycle_node_matcher=matches_action(slam),
                          transition_id=Transition.TRANSITION_CONFIGURE),
        condition=slam_condition,
    )
    slam_activate = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=slam, start_state='configuring', goal_state='inactive',
            entities=[
                LogInfo(msg='[robocup] activating slam_toolbox'),
                EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam),
                                            transition_id=Transition.TRANSITION_ACTIVATE)),
            ],
        ),
        condition=slam_condition,
    )

    predictor_condition = IfCondition(LaunchConfiguration('predictor'))
    ground_segmentation = Node(
        package='ground_segmentation_ros2', executable='ground_segmentation_ros2_node',
        name='ground_segmentation', output='screen',
        parameters=[os.path.join(pkg, 'config', 'ground_segmentation', 'hesai.yaml'), use_sim_time],
        remappings=[('/ground_segmentation/input_pointcloud', '/hesai/points')],
        condition=predictor_condition,
    )
    obstacle_predictor = Node(
        package='obstacle_predictor', executable='dynamic_obstacle_predictor',
        name='dynamic_obstacle_predictor', output='screen',
        parameters=[os.path.join(get_package_share_directory('obstacle_predictor'), 'config',
                                 'dynamic_obstacle_predictor.yaml'), use_sim_time],
        condition=predictor_condition,
    )

    person_follower = Node(
        package='robocup_sim', executable='person_follower.py', name='person_follower',
        output='screen', parameters=[use_sim_time],
        condition=IfCondition(LaunchConfiguration('follow')),
    )
    escort = Node(
        package='robocup_sim', executable='escort.py', name='escort',
        output='screen', parameters=[use_sim_time, {'goal': LaunchConfiguration('escort_goal'),
                                                     'goal_frame': goal_frame}],
        condition=IfCondition(LaunchConfiguration('escort')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('rmw', default_value='rmw_fastrtps_cpp',
                              description='RMW, musi sediet s bridgeom v Isaacu'),
        SetEnvironmentVariable('RMW_IMPLEMENTATION', LaunchConfiguration('rmw')),
        SetEnvironmentVariable('ZENOH_CONFIG_OVERRIDE', ''),
        SetEnvironmentVariable('__NV_PRIME_RENDER_OFFLOAD', '1'),
        SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'nvidia'),
        DeclareLaunchArgument('model', default_value='v2',
                              description='Model robota: v1 (Hokuyo) | v2 (Livox, kamera, Hesai)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('steering', default_value='true',
                              description='rqt_robot_steering, publikuje /cmd_vel'),
        DeclareLaunchArgument('nav', default_value='false',
                              description='Nav2 + slam_toolbox, ciel cez 2D Goal Pose v RViz'),
        DeclareLaunchArgument('planner', default_value='teb',
                              description='Lokalny planner Nav2: dwb | teb | tr'),
        DeclareLaunchArgument('slam', default_value='false',
                              description='Pri nav:=true aj slam_toolbox (mapa pre RViz)'),
        DeclareLaunchArgument('lio', default_value='false',
                              description='Odometria zo Super-LIO, SLAM a ciele v map (Isaac s --lio)'),
        DeclareLaunchArgument('follow', default_value='false',
                              description='Nasledovanie cloveka (potrebuje nav:=true predictor:=true)'),
        DeclareLaunchArgument('escort', default_value='false',
                              description='Robot vedie cloveka do ciela (potrebuje nav:=true predictor:=true)'),
        DeclareLaunchArgument('escort_goal', default_value='-1.929,2.481,3.008',
                              description='Ciel escortu "x,y,yaw" v odom (s lio:=true v map), viac bodov oddelenych medzerou (default bod B v arene)'),
        DeclareLaunchArgument('predictor', default_value='false',
                              description='Segmentacia zeme z Hesai + dynamic_obstacle_predictor'),
        robot_state_publisher,
        scan_relay,
        hesai_lio_points,
        super_lio,
        lio_odom,
        hesai_deskew,
        hesai_to_scan,
        rviz,
        steering,
        nav2,
        slam,
        slam_activate,
        slam_configure,
        ground_segmentation,
        obstacle_predictor,
        person_follower,
        escort,
    ])
