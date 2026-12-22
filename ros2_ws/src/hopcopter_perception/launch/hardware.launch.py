"""The pipeline on the real Hopcopter (docs/hardware_plan.md).

    ros2 launch hopcopter_perception hardware.launch.py state:=vicon map:=known

state:= picks everything the robot relies on, the map included:
  state:=vicon  Vicon only. The state from Vicon, and with map:=lidar the Mid-360's scans placed
                on the Vicon pose (vicon_scan_deskew). FAST-LIO does not run.
  state:=lio    FAST-LIO only. The state from FAST-LIO fused with the IMU, the map from FAST-LIO's
                scans, both anchored by gravity and the floor. Vicon is not used.

Starts, from config/hardware.yaml (the robot's measured geometry):
  - livox_ros_driver2 (config/mid360_hw.json): /livox/lidar (CustomMsg) and /livox/imu (in g);
  - the mount's static TF: base_link -> livox_frame -> the Mid-360's IMU (and, with state:=lio,
    the LiDAR's origin under FAST-LIO's body, which the mapper casts its rays from there);
  - hopcopter_state: /hopcopter/odom, /hopcopter/pose, /hopcopter/imu, TF world -> base_link,
    from Vicon (state:=vicon) or from FAST-LIO and the IMU (state:=lio);
  - FAST-LIO (config/fast_lio_hw.yaml), with state:=lio;
  - lio_anchor: the latched /hopcopter/anchor_ready that hopcopter waits for before it lets the
    operator start. With state:=lio, first the world -> camera_init anchor by gravity and the
    floor, taken while the robot is held still; with state:=vicon there is nothing to anchor
    (Vicon's frame is the world) and it is ready at once;
  - the map (map:=lidar): lidar_elevation_mapper on /hopcopter/cloud_world, the scans that
    vicon_scan_deskew places on the Vicon pose (state:=vicon), or on FAST-LIO's
    /cloud_registered_body (state:=lio). map:=known: a hand-made scenario on /elevation_map;
  - joy_node (/joy, 20 Hz): hopcopter's Start (Circle) and emergency stop (Cross).
The planner and hopcopter run in their own terminals, with their hardware parameter files
(README, "Running on hardware").

Arguments:
  state:=vicon           vicon (Vicon UDP) or lio (FAST-LIO fused with the IMU)
  map:=lidar             lidar (the LiDAR elevation map) or known (a hand-made scenario)
  scenario:=lab_flat     map:=known: elevation_map_publisher's scenario on /elevation_map
  known_scenario:=       map:=lidar: a measured scenario on /elevation_map_known to score the
                         LiDAR map against ("" = none)
  map_size_x:=12.0  map_size_y:=8.0  map_origin_x:=-2.0  map_origin_y:=-4.0
                         map:=lidar: the map's extent in the world frame [m]
  gravity_floor:=fit     state:=lio: z = 0 at a plane fitted to the floor below the robot (fit),
                         or at the floor the robot stands on during the hold (base_height)
  lio_velocity:=false    state:=lio: FAST-LIO publishes its velocity (patches/): fuse it
  driver:=true           false: run livox_ros_driver2 yourself
  joy:=true              false: no gamepad (Start with
                         ros2 service call /hopcopter/start std_srvs/srv/Trigger)
  robot_config:=<file>   config/hardware.yaml
  fast_lio_config:=<file>  driver_config:=<file>
"""

import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _static_tf(name, parent, child, xyz, rpy_rad=(0.0, 0.0, 0.0)):
    args = ['--x', str(xyz[0]), '--y', str(xyz[1]), '--z', str(xyz[2]),
            '--roll', str(rpy_rad[0]), '--pitch', str(rpy_rad[1]), '--yaw', str(rpy_rad[2]),
            '--frame-id', parent, '--child-frame-id', child]
    return Node(package='tf2_ros', executable='static_transform_publisher', name=name,
                arguments=args, output='log')


def _pipeline(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    flag = lambda name: arg(name).lower() in ('1', 'true', 'yes')  # noqa: E731
    state, map_mode = arg('state'), arg('map')
    if state not in ('vicon', 'lio'):
        raise RuntimeError(f"state must be 'vicon' or 'lio', not '{state}'")
    if map_mode not in ('lidar', 'known'):
        raise RuntimeError(f"map must be 'lidar' or 'known', not '{map_mode}'")
    with open(arg('robot_config')) as f:
        cfg = yaml.safe_load(f)
    frames, mount, vicon = cfg['frames'], cfg['mount'], cfg['vicon']
    # state:=vicon relies on Vicon alone, state:=lio on FAST-LIO alone (the map included)
    need_lio = state == 'lio'
    actions = []
    if not cfg.get('measured', False):
        if need_lio or map_mode == 'lidar':
            raise RuntimeError(
                f"{arg('robot_config')}: measured is false. The LiDAR map and the LIO state need "
                "the real mount: measure base_link -> livox_frame and set measured: true "
                "(docs/hardware_plan.md, stage H0)")
        actions.append(LogInfo(msg='WARNING: config/hardware.yaml is not measured yet: '
                                   '/hopcopter/imu is rotated by a placeholder mount'))

    # The Mid-360
    if flag('driver'):
        actions.append(Node(
            package='livox_ros_driver2', executable='livox_ros_driver2_node',
            name='livox_lidar_publisher', output='screen',
            parameters=[{'xfer_format': 1, 'multi_topic': 0, 'data_src': 0, 'publish_freq': 10.0,
                         'output_data_type': 0, 'frame_id': frames['lidar'],
                         'user_config_path': arg('driver_config'),
                         'cmdline_input_bd_code': 'livox0000000001'}]))

    # The mount
    rpy = [math.radians(a) for a in mount['rpy_deg']]
    imu_xyz = cfg['imu_in_lidar']
    actions.append(_static_tf('mount_tf', frames['base'], frames['lidar'], mount['xyz'], rpy))
    actions.append(_static_tf('lidar_imu_tf', frames['lidar'], frames['imu'], imu_xyz))
    if need_lio:
        # FAST-LIO's body is the IMU; the LiDAR's origin under it (FAST-LIO's extrinsic_T)
        actions.append(_static_tf('lio_lidar_tf', 'body', frames['lio_lidar'],
                                  [-v for v in imu_xyz]))

    # The robot's state
    actions.append(Node(
        package='hopcopter_perception', executable='hopcopter_state', output='screen',
        parameters=[{
            'mode': state, 'world_frame': frames['world'], 'base_frame': frames['base'],
            'imu_frame': frames['imu'], 'imu.topic': '/livox/imu', 'imu.acc_scale': 9.80665,
            'imu.clip_g': float(cfg.get('imu_clip_g', 0.0)),
            'vicon.port': int(vicon['port']), 'vicon.object': str(vicon['object']),
            'vicon.item_id': int(vicon['item_id']),
            'vicon.offset_xyz': [float(v) for v in vicon['offset_xyz']],
            'vicon.offset_rpy_deg': [float(v) for v in vicon['offset_rpy_deg']],
            'lio.use_velocity': flag('lio_velocity')}]))

    # FAST-LIO and its anchor
    if need_lio:
        actions.append(Node(
            package='fast_lio', executable='fastlio_mapping', name='laser_mapping',
            parameters=[arg('fast_lio_config')], output='screen'))
    anchor = {'world_frame': frames['world'], 'release_topic': '',
              'ready_topic': '/hopcopter/anchor_ready',
              'single_publisher_topics': ['/livox/lidar', '/livox/imu']}
    if state == 'lio':
        anchor.update({'mode': 'gravity', 'imu_frame': frames['imu'], 'base_frame': frames['base'],
                       'imu_topic': '/livox/imu', 'gravity.floor': arg('gravity_floor')})
    else:
        # Vicon's frame is the world: nothing to anchor, ready at once
        anchor.update({'mode': 'none'})
    actions.append(Node(package='hopcopter_perception', executable='lio_anchor',
                        parameters=[anchor], output='screen'))

    # The map
    known = arg('known_scenario')
    if map_mode == 'lidar':
        if state == 'vicon':
            # The raw scans, each point placed on the Vicon pose at its own time
            actions.append(Node(
                package='hopcopter_perception', executable='vicon_scan_deskew', output='screen',
                parameters=[{'scan_topic': '/livox/lidar', 'pose_topic': '/hopcopter/pose',
                             'out_topic': '/hopcopter/cloud_world',
                             'world_frame': frames['world'], 'base_frame': frames['base'],
                             'lidar_frame': frames['lidar'],
                             'time_offset': float(vicon.get('scan_time_offset', 0.0)),
                             'max_gap': float(vicon.get('scan_max_gap', 0.05))}]))
            cloud, sensor = '/hopcopter/cloud_world', frames['lidar']
        else:
            cloud, sensor = '/cloud_registered_body', frames['lio_lidar']
        actions.append(Node(
            package='hopcopter_perception', executable='lidar_elevation_mapper', output='screen',
            parameters=[{'cloud_topic': cloud,
                         'sensor_frame': sensor, 'map_frame': frames['world'],
                         'map.size_x': float(arg('map_size_x')),
                         'map.size_y': float(arg('map_size_y')),
                         'map.origin_x': float(arg('map_origin_x')),
                         'map.origin_y': float(arg('map_origin_y'))}]))
        if known:
            actions.append(Node(
                package='elevation_map_publisher', executable='elevation_map_publisher_node',
                parameters=[{'scenario': known, 'topic': '/elevation_map_known'}],
                output='screen'))
    else:
        actions.append(Node(
            package='elevation_map_publisher', executable='elevation_map_publisher_node',
            parameters=[{'scenario': arg('scenario'), 'topic': '/elevation_map'}],
            output='screen'))

    if flag('joy'):
        actions.append(Node(package='joy', executable='joy_node', output='screen',
                            parameters=[{'autorepeat_rate': 20.0, 'deadzone': 0.05}]))
    source = 'Vicon' if state == 'vicon' else 'FAST-LIO'
    actions.append(LogInfo(msg=f'Hardware pipeline on {source} only: the state, and '
                               + (f'the LiDAR map placed on {source}' if map_mode == 'lidar'
                                  else f"the {arg('scenario')} map")
                               + ('. Hold the robot still until lio_anchor says Ready.'
                                  if need_lio else '.')))
    return actions


def generate_launch_description():
    share = get_package_share_directory('hopcopter_perception')
    return LaunchDescription([
        DeclareLaunchArgument('state', default_value='vicon'),
        DeclareLaunchArgument('map', default_value='lidar'),
        DeclareLaunchArgument('scenario', default_value='lab_flat'),
        DeclareLaunchArgument('known_scenario', default_value=''),
        DeclareLaunchArgument('map_size_x', default_value='12.0'),
        DeclareLaunchArgument('map_size_y', default_value='8.0'),
        DeclareLaunchArgument('map_origin_x', default_value='-2.0'),
        DeclareLaunchArgument('map_origin_y', default_value='-4.0'),
        DeclareLaunchArgument('gravity_floor', default_value='fit'),
        DeclareLaunchArgument('lio_velocity', default_value='false'),
        DeclareLaunchArgument('driver', default_value='true'),
        DeclareLaunchArgument('joy', default_value='true'),
        DeclareLaunchArgument(
            'robot_config', default_value=os.path.join(share, 'config', 'hardware.yaml')),
        DeclareLaunchArgument(
            'fast_lio_config', default_value=os.path.join(share, 'config', 'fast_lio_hw.yaml')),
        DeclareLaunchArgument(
            'driver_config', default_value=os.path.join(share, 'config', 'mid360_hw.json')),
        OpaqueFunction(function=_pipeline),
    ])
