#!/usr/bin/env python3
# Software License Agreement (BSD License)
#
# Copyright (c) 2021, UFACTORY, Inc.
# All rights reserved.
#
# Author: Vinman <vinman.wen@ufactory.cc> <vinman.cub@gmail.com>

import os
import yaml
from pathlib import Path
from ament_index_python import get_package_share_directory
from ament_index_python.packages import PackageNotFoundError
from launch.actions import LogInfo
from launch.launch_description_sources import load_python_launch_file_as_module
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, RegisterEventHandler
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch.conditions import IfCondition
from launch_ros.substitutions import FindPackageShare
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.actions import OpaqueFunction
from uf_ros_lib.uf_robot_utils import get_xacro_content, generate_ros2_control_params_temp_file
import re
from tempfile import NamedTemporaryFile


# --- Lab change: the Lite 6 gripper in Gazebo Harmonic (see LAB.md) -----------
# Upstream xarm_ros2 (jazzy) loads the Lite gripper (add_gripper:=true) but cannot
# move it in Gazebo Harmonic: xarm_controller ships no lite_gripper_controllers.yaml,
# so lite_gripper_traj_controller has no type, and the URDF names the mimic plugin
# of finger_joint2 in a way gz-sim does not accept. Both are fixed here, in the
# robot_description, so the image's packages stay untouched.
LITE_GRIPPER_MIMIC_PLUGIN = 'gz::sim::systems::GazeboMimicJointPlugin'
# The upstream model's fingers close to a gap of about 4.8 mm and open to 22.6 mm (measured in
# Gazebo); the lab's real gripper closes to a gap of about 21 mm (2026-12-11, fully closed, measured
# from a photo) and holds 25 mm. Each finger is moved outwards by this much, so the simulated gap runs
# from about 20.8 mm to 38.6 mm with the same 8.9 mm of travel per finger.
LITE_GRIPPER_FINGER_SHIFT = 0.008   # m


def lab_widen_lite_gripper(xml, shift=LITE_GRIPPER_FINGER_SHIFT):
    """Move the origin of finger_joint1 by +shift and of finger_joint2 by -shift along y."""
    def move(match):
        x, y, z = (float(v) for v in match.group(3).split())
        y += shift if match.group(2) == '1' else -shift
        return '{}{} {} {}{}'.format(match.group(1), x, y, z, match.group(4))
    pattern = r'(<joint name="[^"]*finger_joint([12])"(?:(?!</joint>).)*?<origin[^>]*?xyz=")([^"]+)(")'
    xml, n = re.subn(pattern, move, xml, flags=re.S)
    assert n == 2, 'lab_widen_lite_gripper: expected two finger joints, found {}'.format(n)
    return xml


def lab_fix_lite_gripper(xml):
    if 'uflite_gripper_link' not in xml:
        return xml
    xml = re.sub(r'name="([^"]*)finger_joint2mimic_joint_plugin"',
                 'name="{}"'.format(LITE_GRIPPER_MIMIC_PLUGIN), xml)
    xml = lab_widen_lite_gripper(xml)
    match = re.search(r'<parameters>([^<]+)</parameters>', xml)
    if not match:
        return xml
    with open(match.group(1).strip(), 'r') as f:
        params = yaml.safe_load(f)
    # Found next to this launch file, not through the install space: with --symlink-install a
    # git pull already brings the new launch code, and the config must not need a rebuild too.
    gripper_yaml = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'lite_gripper_controllers.yaml')
    if not os.path.isfile(gripper_yaml):
        gripper_yaml = os.path.join(get_package_share_directory('xarm_gazebo'), 'config', 'lite_gripper_controllers.yaml')
    with open(gripper_yaml, 'r') as f:
        gripper = yaml.safe_load(f)
    params['controller_manager']['ros__parameters'].update(gripper['controller_manager']['ros__parameters'])
    for name, value in gripper.items():
        if name != 'controller_manager':
            params[name] = value
    with NamedTemporaryFile(mode='w', prefix='launch_params_', delete=False) as h:
        yaml.dump(params, h, default_flow_style=False)
    return xml.replace(match.group(0), '<parameters>{}</parameters>'.format(h.name))

    
def launch_setup(context, *args, **kwargs):
    prefix = LaunchConfiguration('prefix', default='')
    hw_ns = LaunchConfiguration('hw_ns', default='xarm')
    limited = LaunchConfiguration('limited', default=False)
    effort_control = LaunchConfiguration('effort_control', default=False)
    velocity_control = LaunchConfiguration('velocity_control', default=False)
    add_gripper = LaunchConfiguration('add_gripper', default=False)
    add_vacuum_gripper = LaunchConfiguration('add_vacuum_gripper', default=False)
    add_bio_gripper = LaunchConfiguration('add_bio_gripper', default=False)
    dof = LaunchConfiguration('dof', default=7)
    robot_type = LaunchConfiguration('robot_type', default='xarm')
    ros2_control_plugin = LaunchConfiguration('ros2_control_plugin', default='')

    gripper_version = LaunchConfiguration('gripper_version', default='G1')
    
    add_realsense_d435i = LaunchConfiguration('add_realsense_d435i', default=False)
    add_d435i_links = LaunchConfiguration('add_d435i_links', default=True)
    model1300 = LaunchConfiguration('model1300', default=False)
    robot_sn = LaunchConfiguration('robot_sn', default='')
    attach_to = LaunchConfiguration('attach_to', default='world')
    attach_xyz = LaunchConfiguration('attach_xyz', default='"0 0 0"')
    attach_rpy = LaunchConfiguration('attach_rpy', default='"0 0 0"')

    add_other_geometry = LaunchConfiguration('add_other_geometry', default=False)
    geometry_type = LaunchConfiguration('geometry_type', default='box')
    geometry_mass = LaunchConfiguration('geometry_mass', default=0.1)
    geometry_height = LaunchConfiguration('geometry_height', default=0.1)
    geometry_radius = LaunchConfiguration('geometry_radius', default=0.1)
    geometry_length = LaunchConfiguration('geometry_length', default=0.1)
    geometry_width = LaunchConfiguration('geometry_width', default=0.1)
    geometry_mesh_filename = LaunchConfiguration('geometry_mesh_filename', default='')
    geometry_mesh_origin_xyz = LaunchConfiguration('geometry_mesh_origin_xyz', default='"0 0 0"')
    geometry_mesh_origin_rpy = LaunchConfiguration('geometry_mesh_origin_rpy', default='"0 0 0"')
    geometry_mesh_tcp_xyz = LaunchConfiguration('geometry_mesh_tcp_xyz', default='"0 0 0"')
    geometry_mesh_tcp_rpy = LaunchConfiguration('geometry_mesh_tcp_rpy', default='"0 0 0"')
    kinematics_suffix = LaunchConfiguration('kinematics_suffix', default='')
    
    load_controller = LaunchConfiguration('load_controller', default=False)
    show_rviz = LaunchConfiguration('show_rviz', default=False)
    no_gui_ctrl = LaunchConfiguration('no_gui_ctrl', default=False)

    ros_namespace = LaunchConfiguration('ros_namespace', default='').perform(context)
    moveit_config_dump = LaunchConfiguration('moveit_config_dump', default='')

    gz_type = LaunchConfiguration('gz_type', default='gazebo').perform(context)
    gz_type = 'ignition' if gz_type == 'ign' else gz_type
    if ros2_control_plugin.perform(context) == '':
        ros2_control_plugin = 'gz_ros2_control/GazeboSimSystem' if gz_type == 'gz' else 'ign_ros2_control/IgnitionSystem' if gz_type == 'ignition' else 'gazebo_ros2_control/GazeboSystem'

    moveit_config_dump = moveit_config_dump.perform(context)
    moveit_config_dict = yaml.load(moveit_config_dump, Loader=yaml.FullLoader) if moveit_config_dump else {}
    moveit_config_package_name = 'xarm_moveit_config'
    xarm_type = '{}{}'.format(robot_type.perform(context), dof.perform(context) if robot_type.perform(context) in ('xarm', 'lite') else '')
    
    if not moveit_config_dict:
        # ros2 control params
        ros2_control_params = generate_ros2_control_params_temp_file(
            os.path.join(get_package_share_directory('xarm_controller'), 'config', '{}_controllers.yaml'.format(xarm_type)),
            prefix=prefix.perform(context), 
            add_gripper=add_gripper.perform(context) in ('True', 'true'),
            add_bio_gripper=add_bio_gripper.perform(context) in ('True', 'true'),
            ros_namespace=ros_namespace,
            update_rate=1000,
            use_sim_time=True,
            robot_type=robot_type.perform(context)
        )
        # robot_description
        robot_description = {
            'robot_description': get_xacro_content(
                context,
                xacro_file=Path(get_package_share_directory('xarm_description')) / 'urdf' / 'xarm_device.urdf.xacro', 
                dof=dof,
                robot_type=robot_type,
                prefix=prefix,
                hw_ns=hw_ns,
                limited=limited,
                effort_control=effort_control,
                velocity_control=velocity_control,
                model1300=model1300,
                robot_sn=robot_sn,
                attach_to=attach_to,
                attach_xyz=attach_xyz,
                attach_rpy=attach_rpy,
                kinematics_suffix=kinematics_suffix,
                ros2_control_plugin=ros2_control_plugin,
                ros2_control_params=ros2_control_params,
                gripper_version=gripper_version,
                add_gripper=add_gripper,
                add_vacuum_gripper=add_vacuum_gripper,
                add_bio_gripper=add_bio_gripper,
                add_realsense_d435i=add_realsense_d435i,
                add_d435i_links=add_d435i_links,
                add_other_geometry=add_other_geometry,
                geometry_type=geometry_type,
                geometry_mass=geometry_mass,
                geometry_height=geometry_height,
                geometry_radius=geometry_radius,
                geometry_length=geometry_length,
                geometry_width=geometry_width,
                geometry_mesh_filename=geometry_mesh_filename,
                geometry_mesh_origin_xyz=geometry_mesh_origin_xyz,
                geometry_mesh_origin_rpy=geometry_mesh_origin_rpy,
                geometry_mesh_tcp_xyz=geometry_mesh_tcp_xyz,
                geometry_mesh_tcp_rpy=geometry_mesh_tcp_rpy,
            )
        }
        moveit_config_dict = robot_description
    else:
        robot_description = {'robot_description': moveit_config_dict['robot_description']}
    # Lab change: make the Lite gripper movable in Gazebo Harmonic (see lab_fix_lite_gripper)
    robot_description = {'robot_description': lab_fix_lite_gripper(robot_description['robot_description'])}

    # robot state publisher node
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': True}, robot_description],
        remappings=[
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static'),
        ]
    )

    if gz_type == 'gz':
        gazebo_world = PathJoinSubstitution([FindPackageShare('xarm_gazebo'), 'worlds', 'table_gz.world'])
        # ros_gz_sim/launch/gz_sim.launch.py
        gazebo_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
            launch_arguments={
                'gz_args': ' -r -v 3 {} --physics-engine gz-physics-bullet-featherstone-plugin'.format(gazebo_world.perform(context)),
            }.items(),
        )
        # gazebo spawn entity node
        gazebo_spawn_entity_node = Node(
            package="ros_gz_sim",
            executable="create",
            output='screen',
            arguments=[
                '-topic', 'robot_description',
                # '-name', '{}'.format(xarm_type),
                '-name', 'UF_ROBOT',
                '-x', '-0.2',
                '-y', '-0.54' if robot_type.perform(context) == 'uf850' else '-0.5',
                '-z', '1.021',
                # LAB CHANGE (upstream: '1.571'). Upstream turns the robot to face +y, off the edge
                # of the table. -1.571 turns it to face -y, onto the table, towards the tic-tac-toe
                # board of lite6_tictactoe (centre 0.24 m in front of the base axis). See src/xarm_gazebo/LAB.md.
                '-Y', '-1.571',
                # '-allow_renaming', 'true'
            ],
            parameters=[{'use_sim_time': True}],
        )
        # Gz - ROS Bridge
        args = [
            # Clock (GZ -> ROS2)
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            # # Joint states (GZ -> ROS2)
            # '/xarm/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        ]
        if add_realsense_d435i.perform(context) == 'true':
            args.extend([
                '/camera/color/image_raw@sensor_msgs/msg/Image@gz.msgs.Image',
                '/camera/color/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo',
                '/camera/infra1/image_raw@sensor_msgs/msg/Image@gz.msgs.Image',
                '/camera/infra1/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo',
                '/camera/infra2/image_raw@sensor_msgs/msg/Image@gz.msgs.Image',
                '/camera/infra2/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo',
                '/camera/depth/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked',
                '/camera/depth/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo',
                '/camera/depth/image@sensor_msgs/msg/Image@gz.msgs.Image',
            ])
        gz_bridge = Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=args,
            remappings=[
                # ('/world/empty/model/UF_ROBOT/joint_state', 'joint_states'),
                # ('/camera/depth/image', '/camera/depth/image_raw'),
            ],
            output='screen'
        )
    elif gz_type == 'ignition':
        gazebo_world = PathJoinSubstitution([FindPackageShare('xarm_gazebo'), 'worlds', 'table_gz.world'])
        # ros_ign_gazebo/launch/ign_gazebo.launch.py
        gazebo_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('ros_ign_gazebo'), 'launch', 'ign_gazebo.launch.py'])),
            launch_arguments={
                'ign_args': ' -r -v 3 {}'.format(gazebo_world.perform(context)),
            }.items(),
        )
        # gazebo spawn entity node
        gazebo_spawn_entity_node = Node(
            package="ros_ign_gazebo",
            executable="create",
            output='screen',
            arguments=[
                '-topic', 'robot_description',
                # '-name', '{}'.format(xarm_type),
                '-name', 'UF_ROBOT',
                '-x', '-0.2',
                '-y', '-0.54' if robot_type.perform(context) == 'uf850' else '-0.5',
                '-z', '1.021',
                '-Y', '1.571',
                # '-allow_renaming', 'true'
            ],
            parameters=[{'use_sim_time': True}],
        )
        # IGN - ROS Bridge
        args = [
            # Clock (IGN -> ROS2)
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            # # Joint states (IGN -> ROS2)
            # '/xarm/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model',
        ]
        if add_realsense_d435i.perform(context) == 'true':
            args.extend([
                '/camera/color/image_raw@sensor_msgs/msg/Image@ignition.msgs.Image',
                '/camera/color/camera_info@sensor_msgs/msg/CameraInfo@ignition.msgs.CameraInfo',
                '/camera/infra1/image_raw@sensor_msgs/msg/Image@ignition.msgs.Image',
                '/camera/infra1/camera_info@sensor_msgs/msg/CameraInfo@ignition.msgs.CameraInfo',
                '/camera/infra2/image_raw@sensor_msgs/msg/Image@ignition.msgs.Image',
                '/camera/infra2/camera_info@sensor_msgs/msg/CameraInfo@ignition.msgs.CameraInfo',
                '/camera/depth/points@sensor_msgs/msg/PointCloud2@ignition.msgs.PointCloudPacked',
                '/camera/depth/camera_info@sensor_msgs/msg/CameraInfo@ignition.msgs.CameraInfo',
                '/camera/depth/image@sensor_msgs/msg/Image@ignition.msgs.Image',
            ])
        gz_bridge = Node(
            package='ros_ign_bridge',
            executable='parameter_bridge',
            arguments=args,
            # remappings=[
            #     ('/xarm/joint_states', 'joint_states'),
            # ],
            output='screen'
        )
    else:
        gazebo_world = PathJoinSubstitution([FindPackageShare('xarm_gazebo'), 'worlds', 'table.world'])
        # gazebo_ros/launch/gazebo.launch.py
        gazebo_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('gazebo_ros'), 'launch', 'gazebo.launch.py'])),
            launch_arguments={
                'world': gazebo_world,
                'server_required': 'true',
                'gui_required': 'true',
            }.items(),
        )
        # gazebo spawn entity node
        gazebo_spawn_entity_node = Node(
            package="gazebo_ros",
            executable="spawn_entity.py",
            output='screen',
            arguments=[
                '-topic', 'robot_description',
                # '-entity', '{}'.format(xarm_type),
                '-entity', 'UF_ROBOT',
                '-x', '-0.2',
                '-y', '-0.54' if robot_type.perform(context) == 'uf850' else '-0.5',
                '-z', '1.021',
                '-Y', '1.571',
            ],
            parameters=[{'use_sim_time': True}],
        )

    # rviz with moveit configuration
    rviz_config_file = PathJoinSubstitution([FindPackageShare(moveit_config_package_name), 'rviz', 'planner.rviz' if no_gui_ctrl.perform(context) == 'true' else 'moveit.rviz'])
    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        parameters=[
            {
                'robot_description': moveit_config_dict.get('robot_description', ''),
                'robot_description_semantic': moveit_config_dict.get('robot_description_semantic', ''),
                'robot_description_kinematics': moveit_config_dict.get('robot_description_kinematics', {}),
                'robot_description_planning': moveit_config_dict.get('robot_description_planning', {}),
                'planning_pipelines': moveit_config_dict.get('planning_pipelines', {}),
                'use_sim_time': True
            }
        ],
        # condition=IfCondition(show_rviz),
        remappings=[
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static'),
        ]
    )

    # Load controllers
    controllers = [
        'joint_state_broadcaster',
        '{}{}_traj_controller'.format(prefix.perform(context), xarm_type),
    ]
    if add_gripper.perform(context) in ('True', 'true'):
        controllers.append('{}{}_gripper_traj_controller'.format(prefix.perform(context), robot_type.perform(context)))
    elif robot_type.perform(context) != 'lite' and add_bio_gripper.perform(context) in ('True', 'true'):
        controllers.append('{}bio_gripper_traj_controller'.format(prefix.perform(context)))
    
    controller_nodes = []
    if load_controller.perform(context) in ('True', 'true'):
        for controller in controllers:
            controller_nodes.append(Node(
                package='controller_manager',
                executable='spawner',
                output='screen',
                arguments=[
                    controller,
                    '--controller-manager', '{}/controller_manager'.format(ros_namespace)
                ],
                parameters=[{'use_sim_time': True}],
            ))

    nodes = [
        RegisterEventHandler(
            event_handler=OnProcessStart(
                target_action=robot_state_publisher_node,
                on_start=gazebo_launch,
            )
        ),
        RegisterEventHandler(
            event_handler=OnProcessStart(
                target_action=robot_state_publisher_node,
                on_start=gazebo_spawn_entity_node,
            )
        ),
        RegisterEventHandler(
            condition=IfCondition(show_rviz),
            event_handler=OnProcessExit(
                target_action=gazebo_spawn_entity_node,
                on_exit=rviz2_node,
            )
        ),
        robot_state_publisher_node
    ]

    if gz_type == 'gz' or gz_type == 'ignition':
        nodes.append(RegisterEventHandler(
            event_handler=OnProcessStart(
                target_action=robot_state_publisher_node,
                on_start=gz_bridge,
            )
        ))
        # Lab change: the tic-tac-toe board and its marks (package lite6_tictactoe). The upstream
        # worlds are hard-coded, so they are spawned into the running one: the spawner waits for
        # Gazebo, puts them in, and exits. spawn_board:=false leaves the table empty. See LAB.md.
        if LaunchConfiguration('spawn_board', default='true').perform(context).lower() == 'true':
            try:
                get_package_share_directory('lite6_tictactoe')
                nodes.append(Node(package='lite6_tictactoe', executable='spawn_board', output='screen'))
            except PackageNotFoundError:
                nodes.append(LogInfo(msg='lite6_tictactoe is not built: no tic-tac-toe board. Run  lab build  and open a new shell.'))

    if len(controller_nodes) > 0:
        nodes.append(RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=gazebo_spawn_entity_node,
                on_exit=controller_nodes,
            )
        ))

    return nodes


def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function=launch_setup)
    ])
