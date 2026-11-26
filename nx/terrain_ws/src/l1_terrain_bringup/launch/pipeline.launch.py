"""Sensor-only preview launch. The session runner owns the Unix sensor source/sink."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler, OpaqueFunction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
import numpy as np
import yaml


def launch_nodes(context):
    p = get_package_share_directory('l1_terrain_bringup')
    sim = ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool)
    path = Path(LaunchConfiguration('calibration_file').perform(context))
    ext = yaml.safe_load(path.read_text())['extrinsic_transforms']
    T = np.asarray(ext['lidar_front_to_imu_front'],dtype=float)
    if (T.shape != (4,4) or not np.isfinite(T).all() or not np.allclose(T[3],[0,0,0,1])
            or not np.allclose(T[:3,:3].T@T[:3,:3],np.eye(3),atol=1e-5)
            or not np.isclose(np.linalg.det(T[:3,:3]),1,atol=1e-5)):
        raise ValueError('LiDAR/IMU calibration is not a rigid transform')
    nodes = [
        Node(package='l1_indoor_bringup',executable='livox_adapter',parameters=[{'use_sim_time':sim}],output='screen'),
        Node(package='fast_lio',executable='fastlio_mapping',parameters=[p+'/config/fastlio.yaml',
             {'use_sim_time':sim,'publish_tf':False,'critical_imu_reliable':True,'map_file_path':LaunchConfiguration('map_file'),
              'mapping.extrinsic_T':T[:3,3].tolist(),'mapping.extrinsic_R':T[:3,:3].ravel().tolist()}],
             remappings=[('/Odometry','/terrain/lio/odom'),('/cloud_registered_body','/terrain/lio/body_cloud'),
                         ('/cloud_registered','/terrain/lio/world_cloud'),('/path','/terrain/lio/path')],output='screen'),
        Node(package='l1_terrain_bringup',executable='lio_state_adapter.py',parameters=[{'use_sim_time':sim,
             'calibration_file':LaunchConfiguration('calibration_file')}],output='screen'),
        Node(package='l1_elevation_mapping',executable='elevation_mapper',parameters=[get_package_share_directory('l1_elevation_mapping')+'/config/elevation.yaml',{'use_sim_time':sim,
             'save_path':LaunchConfiguration('save_path'),'publish_hz':ParameterValue(LaunchConfiguration('terrain_publish_hz'),value_type=float),
             'require_reference_seed':ParameterValue(LaunchConfiguration('require_reference_seed'),value_type=bool),
             'reference_session_id':ParameterValue(LaunchConfiguration('reference_session_id'),value_type=str)}],output='screen'),
        Node(package='l1_terrain_costmap',executable='cost_producer.py',parameters=[{'use_sim_time':sim,
             'capabilities_file':get_package_share_directory('l1_elevation_mapping')+'/config/robot_capabilities.yaml'}],output='screen'),
    ]
    handlers = [RegisterEventHandler(OnProcessExit(target_action=node,
                on_exit=[EmitEvent(event=Shutdown(reason='Terrain core node exited; session must restart'))]))
                for node in nodes]
    return handlers + nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time',default_value='false'),
        DeclareLaunchArgument('terrain_publish_hz',default_value='5.0'),
        DeclareLaunchArgument('require_reference_seed',default_value='false'),
        DeclareLaunchArgument('reference_session_id',default_value=''),
        DeclareLaunchArgument('calibration_file',default_value='/ota/calibration_results.yaml'),
        DeclareLaunchArgument('map_file',default_value='/tmp/l1-terrain-preview-map.pcd'),
        DeclareLaunchArgument('save_path',default_value='/tmp/l1-terrain-preview-save'),
        OpaqueFunction(function=launch_nodes),
    ])
