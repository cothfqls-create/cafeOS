"""Isolated MoveIt scene with mock or read-only measured joint states."""
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import yaml
import xacro
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


ROOT = Path(__file__).resolve().parent


def nodes(context):
    config=ROOT/'config'
    def load(name):
        return yaml.safe_load((config/name).read_text())
    robot=xacro.process_file(str(config/'e0509.urdf.xacro')).toxml()
    srdf=(config/'dsr.srdf').read_text()
    with_cup = IfCondition(LaunchConfiguration('cup')).evaluate(context)
    live_joints = IfCondition(LaunchConfiguration('live_joints')).evaluate(context)
    grasp_preview = IfCondition(LaunchConfiguration('grasp_preview')).evaluate(context)
    if live_joints and os.environ.get('ROS_DOMAIN_ID') != '49':
        raise RuntimeError('Start the live view with scripts/simulation.sh in isolated ROS domain 49')
    if grasp_preview and not (live_joints and with_cup):
        raise RuntimeError('grasp_preview requires the isolated read-only live-joint cup scene')
    if with_cup:
        sys.path.insert(0, str(ROOT.parent/'description'))
        from display_model import create_model

        mock = ET.fromstring(robot)
        mounted = ET.fromstring(create_model(static_fingers=not grasp_preview, collision_envelope=not grasp_preview))
        for path in ("link[@name='world']", "joint[@name='world_fixed']", 'ros2_control'):
            mounted.append(mock.find(path))
        robot = ET.tostring(mounted, encoding='unicode')
        semantic_model = ET.fromstring(srdf)
        semantic_model.set('name', mounted.get('name'))
        pairs = [('link_6', 'rh_p12_rn_base')]
        if mounted.find("link[@name='rh_p12_rn_adapter']") is not None:
            pairs.extend([('link_6', 'rh_p12_rn_adapter'), ('rh_p12_rn_adapter', 'rh_p12_rn_base')])
        if grasp_preview:
            for side in ('l', 'r'):
                first, second = f'rh_p12_rn_{side}1', f'rh_p12_rn_{side}2'
                pairs.extend([('rh_p12_rn_base', first), (first, second)])
        for first, second in pairs:
            ET.SubElement(semantic_model, 'disable_collisions', link1=first, link2=second, reason='Adjacent')
        srdf = ET.tostring(semantic_model, encoding='unicode')
    desc={'robot_description':ParameterValue(robot,value_type=str)}
    semantic={'robot_description_semantic':srdf}
    moveit_params=[desc,semantic,{'robot_description_kinematics':load('kinematics.yaml'),
       'robot_description_planning':load('joint_limits.yaml'),
       'planning_pipelines':['ompl'],'default_planning_pipeline':'ompl',
       'ompl':load('ompl_planning.yaml'),'allow_trajectory_execution':False},load('moveit_controllers.yaml')]
    actions = [
      Node(package='robot_state_publisher',executable='robot_state_publisher',namespace='e0509_sim',parameters=[desc]),
      Node(package='moveit_ros_move_group',executable='move_group',namespace='e0509_sim',parameters=moveit_params,remappings=[('/joint_states','/e0509_sim/joint_states')])
    ]
    if live_joints:
        actions.append(ExecuteProcess(
            cmd=[sys.executable, str(ROOT/'live_joint_state_bridge.py'),
                 '--source-domain', LaunchConfiguration('joint_source_domain'),
                 '--source-topic', LaunchConfiguration('joint_source_topic'),
                 *(['--preview-gripper'] if grasp_preview else [])],
            name='live_joint_state_bridge', output='screen'))
    else:
        actions.extend([
            Node(package='controller_manager',executable='ros2_control_node',namespace='e0509_sim',parameters=[desc,{'update_rate':50,'joint_state_broadcaster.type':'joint_state_broadcaster/JointStateBroadcaster',
             'dsr_moveit_controller.type':'joint_trajectory_controller/JointTrajectoryController'}],remappings=[('~/robot_description','/e0509_sim/robot_description')]),
            Node(package='controller_manager',executable='spawner',arguments=['joint_state_broadcaster','-c','/e0509_sim/controller_manager']),
            Node(package='controller_manager',executable='spawner',namespace='e0509_sim',arguments=['dsr_moveit_controller','-c','/e0509_sim/controller_manager','--param-file',str(config/'sim_trajectory_controller.yaml')]),
        ])
    if with_cup:
        scene_parameters = []
        for parameter in ('cup_x', 'cup_y', 'xy_range', 'seed'):
            argument = parameter if parameter.startswith('cup_') else f'cup_{parameter}'
            parse = int if parameter == 'seed' else float
            value = parse(LaunchConfiguration(argument).perform(context))
            scene_parameters.extend(['-p', f'{parameter}:={value}'])
        with_tray = IfCondition(LaunchConfiguration('cup_tray')).evaluate(context)
        if with_tray and not (ROOT/'meshes'/'pinky_cup_holder_60mm.stl').is_file():
            raise RuntimeError('Supply a local 60 mm tray STL in moveit/meshes before enabling cup_tray')
        scene_parameters.extend(['-p', f'cup_tray:={str(with_tray).lower()}'])
        cup_z = LaunchConfiguration('cup_z').perform(context)
        if cup_z != 'auto':
            scene_parameters.extend(['-p', f'cup_z:={float(cup_z)}'])
        actions.append(ExecuteProcess(
            cmd=[sys.executable, str(ROOT/'cup_scene.py'), '--ros-args', '-r', '__ns:=/e0509_sim',
                 *scene_parameters],
            name='cup_scene', output='screen'))
    actions.append(Node(package='rviz2', executable='rviz2', namespace='e0509_sim',
                        condition=IfCondition(LaunchConfiguration('rviz')),
                        arguments=['-d', str(config/'cup_scene.rviz')], parameters=moveit_params,
                        remappings=[('/joint_states','/e0509_sim/joint_states')]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('cup', default_value='false'),
        DeclareLaunchArgument('rviz', default_value=LaunchConfiguration('cup')),
        DeclareLaunchArgument('live_joints', default_value='false'),
        DeclareLaunchArgument('grasp_preview', default_value='false'),
        DeclareLaunchArgument('joint_source_domain', default_value='0'),
        DeclareLaunchArgument('joint_source_topic', default_value='/dsr01/joint_states'),
        DeclareLaunchArgument('cup_x', default_value='0.4'),
        DeclareLaunchArgument('cup_y', default_value='0.0'),
        DeclareLaunchArgument('cup_z', default_value='auto'),
        DeclareLaunchArgument('cup_tray', default_value='false'),
        DeclareLaunchArgument('cup_xy_range', default_value='0.03'),
        DeclareLaunchArgument('cup_seed', default_value='42'),
        OpaqueFunction(function=nodes),
    ])
