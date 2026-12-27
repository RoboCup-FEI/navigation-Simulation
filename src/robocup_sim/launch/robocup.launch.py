# ROS strana simulacie: popis robota, relay lidaru, RViz, ovladanie cez rqt
# a volitelne Nav2 + slam_toolbox. Spusta ho ../../../run.sh, ked Isaac
# publikuje /clock. Rucne:
#   ros2 launch robocup_sim robocup.launch.py [nav:=true planner:=teb|dwb|tr] [predictor:=true]
#                                             [follow:=true | escort:=true escort_goal:=x,y,yaw]
# robot:=caster (predvolene) | mrvk. Caster: popis z caster_description, /scan_front a
# /scan_rear z dvoch lidarov Fairy (/rslidar_points_front, _rear), Nav2 len s TEB, zatial bez prediktora, follow a escortu.
# lio:=true: odom -> robot pocita Super-LIO (MRVK Hesai + IMU, caster predny Fairy a jeho
# IMU; workspace ~/lio_ws), map -> odom
# slam_toolbox a Nav2 ma ciele v map. Isaac musi bezat s --lio, inak TF publikuju dvaja.
# amcl:=true (caster, s lio:=true): map -> odom pocita AMCL v znamej mape maps/arena.yaml
# (isaac/make_arena_map.py) namiesto slam_toolbox.
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch.events import matches_action
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition


CASTER_UNSUPPORTED = ('predictor', 'follow', 'escort')


def check_robot(context):
    if LaunchConfiguration('robot').perform(context) != 'caster':
        if LaunchConfiguration('amcl').perform(context) == 'true':
            raise RuntimeError('amcl:=true je zatial len pre robot:=caster')
        return []
    used = [a for a in CASTER_UNSUPPORTED if LaunchConfiguration(a).perform(context) == 'true']
    if used:
        raise RuntimeError(f"robot:=caster zatial nepodporuje {', '.join(used)}:=true (pouzi robot:=mrvk)")
    amcl = LaunchConfiguration('amcl').perform(context) == 'true'
    if amcl and LaunchConfiguration('lio').perform(context) != 'true':
        raise RuntimeError('amcl:=true potrebuje lio:=true')
    if (LaunchConfiguration('nav').perform(context) == 'true'
            and LaunchConfiguration('planner').perform(context) != 'teb'):
        raise RuntimeError('robot:=caster ma Nav2 parametre len pre planner:=teb')
    return []


def generate_launch_description():
    pkg = get_package_share_directory('robocup_sim')
    robot = LaunchConfiguration('robot')
    mrvk_urdf = os.path.join(get_package_share_directory('robocup_description'), 'urdf')
    caster_xacro = os.path.join(get_package_share_directory('caster_description'),
                                'description', 'caster.xacro')
    model = PythonExpression([
        f"'{caster_xacro}' if '", robot, "' == 'caster' else '", mrvk_urdf, "/' + ",
        "('robot_v2.urdf.xacro' if '", LaunchConfiguration('model'),
        "' == 'v2' else 'robot.urdf.xacro')"])
    use_sim_time = {'use_sim_time': True}

    def mrvk_model(op):  # MRVK a model == / != v1
        return IfCondition(PythonExpression(
            ["'", robot, "' == 'mrvk' and '", LaunchConfiguration('model'), f"' {op} 'v1'"]))

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen',
        # str: bez toho launch skusa vystup xacro parsovat ako YAML a padne, ak URDF
        # obsahuje napr. dvojbodku s medzerou v komentari
        parameters=[{'robot_description': ParameterValue(Command(['xacro ', model]), value_type=str),
                     'use_sim_time': True}],
    )
    # /scan pre Nav2 a slam_toolbox: caster rez point cloudu Fairy, MRVK v1 z 2D lidaru,
    # v2 rez point cloudu Hesai XT16
    scan_relay = Node(
        package='robocup_sim', executable='scan_no_hit_to_inf.py', output='screen',
        parameters=[use_sim_time],
        remappings=[('scan_in', '/scan_raw'), ('scan_out', '/scan')],
        condition=mrvk_model('=='),
    )
    hesai_deskew = Node(
        package='robocup_sim', executable='hesai_deskew.py', name='hesai_deskew',
        output='screen', parameters=[use_sim_time],
        remappings=[('points_in', '/hesai/points_raw'), ('points_out', '/hesai/points')],
        condition=mrvk_model('!='),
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
        condition=mrvk_model('!='),
    )
    # Caster ma dva Fairy (vpredu a vzadu), kazdy vidi aj vlastne telo: self_filter vyhodi
    # body v kvadri robota (footprint + 2 cm), inak by boli prekazkami pri tele. Scan ma
    # kazdy lidar vlastny, costmapa ich spaja (nav2_params_caster.yaml).
    # base_link je 0.19 m nad zemou: body od 5 cm nad zemou po 0.49 m
    caster_scans = []
    for side in ('front', 'rear'):
        caster_scans += [
            Node(
                package='robocup_sim', executable='self_filter.py',
                name=f'caster_self_filter_{side}', output='screen',
                parameters=[use_sim_time, {'base_frame': 'base_link',
                                           'box': [-0.66, 0.29, -0.39, 0.39],
                                           'band': [-0.14, 0.30]}],
                remappings=[('points_in', f'/rslidar_points_{side}'),
                            ('points_out', f'/rslidar_points_{side}/filtered')],
                condition=LaunchConfigurationEquals('robot', 'caster'),
            ),
            Node(
                package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
                name=f'caster_to_scan_{side}', output='screen',
                parameters=[{'use_sim_time': True, 'target_frame': 'base_link',
                             'min_height': -0.14, 'max_height': 0.30,
                             'angle_min': -math.pi, 'angle_max': math.pi,
                             'angle_increment': math.radians(0.25), 'scan_time': 0.1,
                             'range_min': 0.1, 'range_max': 150.0, 'use_inf': True,
                             'transform_tolerance': 0.1}],
                remappings=[('cloud_in', f'/rslidar_points_{side}/filtered'),
                            ('scan', f'/scan_{side}')],
                condition=LaunchConfigurationEquals('robot', 'caster'),
            ),
        ]
    # slam_toolbox berie len jeden scan
    scan_merge = Node(
        package='robocup_sim', executable='scan_merge.py', output='screen',
        parameters=[use_sim_time], condition=LaunchConfigurationEquals('robot', 'caster'),
    )

    def lio_robot(name):
        return IfCondition(PythonExpression(
            ["'", LaunchConfiguration('lio'), "' == 'true' and '", robot, f"' == '{name}'"]))

    hesai_lio_points = Node(
        package='robocup_sim', executable='hesai_lio_points.py', name='hesai_lio_points',
        output='screen', parameters=[use_sim_time],
        remappings=[('points_in', '/hesai/points_raw'), ('points_out', '/hesai/points_lio')],
        condition=lio_robot('mrvk'),
    )
    # 1.35 MB cloud: kazdy 4. azimut a 2. kanal = do 512 kB (preco, pise hesai_lio_points.py)
    fairy_lio_points = Node(
        package='robocup_sim', executable='hesai_lio_points.py', name='fairy_lio_points',
        output='screen',
        parameters=[use_sim_time, {'top_elevation_deg': 16.0, 'elevation_step_deg': 32.0 / 95.0,
                                   'rings': 96, 'azimuth_step_deg': 0.25, 'column_step': 4,
                                   'ring_step': 2, 'reliable': True,
                                   'box': [-0.66, 0.29, -0.39, 0.39]}],
        remappings=[('points_in', '/rslidar_points_front'),
                    ('points_out', '/rslidar_points_front/lio')],
        condition=lio_robot('caster'),
    )
    lio_params = {'mrvk': 'hesai_sim.yaml', 'caster': 'fairy_sim.yaml'}
    super_lio = [Node(
        package='super_lio', executable='super_lio_node', name='super_lio', output='screen',
        parameters=[os.path.join(pkg, 'config', 'lio', lio_params[name]), use_sim_time],
        # jeho TF world -> imu nepatri do stromu robota
        remappings=[('/tf', '/lio/tf')],
        condition=lio_robot(name),
    ) for name in lio_params]
    # koren TF stromu castera je base_footprint
    lio_odom = [Node(
        package='robocup_sim', executable='lio_odom.py', name='lio_odom', output='screen',
        parameters=[use_sim_time, {'imu_frame': imu_frame, 'base_frame': base_frame,
                                   'initial_pose_topic': '/ground_truth/odom'}],
        condition=lio_robot(name),
    ) for name, imu_frame, base_frame in (('mrvk', 'livox_frame', 'base_link'),
                                          ('caster', 'lidar_front_link', 'base_footprint'))]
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
                          'robot': robot,
                          'map': LaunchConfiguration('lio'),
                          'amcl': LaunchConfiguration('amcl'),
                          'cmd_vel_out': '/cmd_vel'}.items(),
        condition=IfCondition(nav),
    )
    # slam_toolbox je od Jazzy lifecycle node: po starte ho treba nakonfigurovat
    # a aktivovat, inak zostane unconfigured a nepublikuje /map ani map->odom
    slam_condition = IfCondition(PythonExpression(
        ["'", nav, "' == 'true' and '", LaunchConfiguration('amcl'), "' != 'true' and 'true' in ('",
         LaunchConfiguration('slam'), "', '", LaunchConfiguration('lio'), "')"]))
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

    amcl_condition = IfCondition(LaunchConfiguration('amcl'))
    pose = {f'initial_pose.{axis}': ParameterValue(LaunchConfiguration(f'start_{axis}'),
                                                   value_type=float) for axis in ('x', 'y', 'yaw')}
    localization = [
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen', condition=amcl_condition,
             parameters=[use_sim_time, {'yaml_filename': LaunchConfiguration('map_file')}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             condition=amcl_condition,
             parameters=[os.path.join(pkg, 'config', 'nav2', 'nav2_params_amcl.yaml'),
                         use_sim_time, pose]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen', condition=amcl_condition,
             parameters=[use_sim_time, {'autostart': True, 'node_names': ['map_server', 'amcl']}]),
    ]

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
        DeclareLaunchArgument('robot', default_value='caster',
                              description='Robot: caster | mrvk, musi sediet s --robot v Isaacu'),
        DeclareLaunchArgument('model', default_value='v2',
                              description='Model MRVK: v1 (Hokuyo) | v2 (Livox, kamera, Hesai)'),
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
        DeclareLaunchArgument('amcl', default_value='false',
                              description='AMCL v znamej mape namiesto slam_toolbox (s lio:=true)'),
        DeclareLaunchArgument('map_file', default_value=os.path.join(pkg, 'maps', 'arena.yaml'),
                              description='Mapa pre amcl:=true'),
        *[DeclareLaunchArgument(f'start_{axis}', default_value='0.0',
                                description=f'Startova poza robota v map ({axis}) pre AMCL')
          for axis in ('x', 'y', 'yaw')],
        DeclareLaunchArgument('follow', default_value='false',
                              description='Nasledovanie cloveka (potrebuje nav:=true predictor:=true)'),
        DeclareLaunchArgument('escort', default_value='false',
                              description='Robot vedie cloveka do ciela (potrebuje nav:=true predictor:=true)'),
        DeclareLaunchArgument('escort_goal', default_value='-1.929,2.481,3.008',
                              description='Ciel escortu "x,y,yaw" v odom (s lio:=true v map), viac bodov oddelenych medzerou (default bod B v arene)'),
        DeclareLaunchArgument('predictor', default_value='false',
                              description='Segmentacia zeme z Hesai + dynamic_obstacle_predictor'),
        OpaqueFunction(function=check_robot),
        robot_state_publisher,
        *caster_scans,
        scan_merge,
        scan_relay,
        hesai_lio_points,
        fairy_lio_points,
        *super_lio,
        *lio_odom,
        hesai_deskew,
        hesai_to_scan,
        rviz,
        steering,
        nav2,
        slam,
        slam_activate,
        slam_configure,
        *localization,
        ground_segmentation,
        obstacle_predictor,
        person_follower,
        escort,
    ])
