#!/usr/bin/env python3
"""Generate JetBot-specific Nav2 Humble config from installed upstream defaults.

Run in Ubuntu after sourcing ROS Humble. Does not start ROS or move the robot.
Original installed Nav2 settings and source SLAM config are not modified.
Robot radius is a starting estimate; verify it encloses the actual Webots model.
"""
import argparse
from copy import deepcopy
from datetime import datetime
import math
import os
from pathlib import Path
import shutil

import yaml


def build_config(default, map_path, radius=0.13):
    config = deepcopy(default)

    def params(name):
        if name not in config or 'ros__parameters' not in config[name]:
            raise ValueError(f'Missing {name} in Nav2 defaults. Expected ROS 2 Humble.')
        return config[name]['ros__parameters']

    def set_sim_time(value):
        if isinstance(value, dict):
            if 'ros__parameters' in value:
                value['ros__parameters']['use_sim_time'] = True
            for item in value.values():
                set_sim_time(item)
    set_sim_time(config)
    params('amcl').update({
        'base_frame_id': 'base_link', 'odom_frame_id': 'odom',
        'global_frame_id': 'map', 'scan_topic': '/scan',
        'laser_min_range': 0.12, 'laser_max_range': 8.0,
        'update_min_d': 0.03, 'update_min_a': 0.05,
        'transform_tolerance': 0.5,
        'set_initial_pose': False, 'tf_broadcast': True,
        'alpha1': 0.05, 'alpha2': 0.05, 'alpha3': 0.05, 'alpha4': 0.05,
    })
    params('map_server')['yaml_filename'] = str(map_path)
    params('bt_navigator').update({
        'global_frame': 'map', 'robot_base_frame': 'base_link', 'odom_topic': '/odom'
    })
    controller = params('controller_server')
    controller.update({
        'controller_frequency': 10.0, 'odom_topic': '/odom',
        'min_x_velocity_threshold': 0.001, 'min_y_velocity_threshold': 0.001,
        'min_theta_velocity_threshold': 0.001,
    })
    progress_name = controller.get('progress_checker_plugin', 'progress_checker')
    controller[progress_name].update({
        'required_movement_radius': 0.05, 'movement_time_allowance': 30.0
    })
    for name in controller['goal_checker_plugins']:
        controller[name].update({'xy_goal_tolerance': 0.10, 'yaw_goal_tolerance': 0.25})
    follow = controller['FollowPath']
    follow.update({
        'debug_trajectory_details': False,
        'min_vel_x': 0.0, 'min_vel_y': 0.0,
        'max_vel_x': 0.06, 'max_vel_y': 0.0, 'max_vel_theta': 0.40,
        'min_speed_xy': 0.0, 'max_speed_xy': 0.06, 'min_speed_theta': 0.0,
        'acc_lim_x': 0.15, 'acc_lim_y': 0.0, 'acc_lim_theta': 0.60,
        'decel_lim_x': -0.20, 'decel_lim_y': 0.0, 'decel_lim_theta': -0.60,
        'vx_samples': 12, 'vy_samples': 1, 'vtheta_samples': 20,
        'sim_time': 2.5, 'linear_granularity': 0.02,
        'transform_tolerance': 0.5, 'xy_goal_tolerance': 0.10,
        'trans_stopped_velocity': 0.01,
        'PathAlign.forward_point_distance': 0.05,
        'GoalAlign.forward_point_distance': 0.05,
    })
    for name, frame in (('local_costmap', 'odom'), ('global_costmap', 'map')):
        costmap = config[name][name]['ros__parameters']
        costmap.update({
            'global_frame': frame, 'robot_base_frame': 'base_link',
            'robot_radius': radius, 'footprint_padding': 0.01,
            'resolution': 0.05, 'transform_tolerance': 0.5,
            'always_send_full_costmap': True,
            'plugins': (['obstacle_layer', 'inflation_layer'] if name == 'local_costmap'
                        else ['static_layer', 'obstacle_layer', 'inflation_layer']),
        })
        costmap.pop('footprint', None)
        costmap.pop('voxel_layer', None)
        costmap['inflation_layer'] = {
            'plugin': 'nav2_costmap_2d::InflationLayer',
            'cost_scaling_factor': 5.0, 'inflation_radius': max(0.25, radius + 0.05),
        }
        costmap['static_layer'] = {
            'plugin': 'nav2_costmap_2d::StaticLayer',
            'map_subscribe_transient_local': True,
        }
        costmap['obstacle_layer'] = {
            'plugin': 'nav2_costmap_2d::ObstacleLayer', 'enabled': True,
            'observation_sources': 'scan',
            'scan': {
                'topic': '/scan', 'data_type': 'LaserScan',
                'clearing': True, 'marking': True,
                'max_obstacle_height': 2.0,
                'raytrace_max_range': 8.0, 'raytrace_min_range': 0.12,
                'obstacle_max_range': 7.5, 'obstacle_min_range': 0.12,
                # Do not assume inf is free: Webots also uses it below minRange.
                'inf_is_valid': False,
            },
        }
        if name == 'local_costmap':
            costmap.update({'rolling_window': True, 'width': 3, 'height': 3,
                            'update_frequency': 5.0, 'publish_frequency': 2.0})
        else:
            costmap.update({'track_unknown_space': True, 'update_frequency': 2.0,
                            'publish_frequency': 1.0})
    planner = params('planner_server')
    planner['expected_planner_frequency'] = 1.0
    planner['GridBased'].update({'use_astar': True, 'allow_unknown': False, 'tolerance': 0.15})
    params('behavior_server').update({
        'global_frame': 'odom', 'robot_base_frame': 'base_link',
        'transform_tolerance': 0.5, 'max_rotational_vel': 0.4,
        'min_rotational_vel': 0.1, 'rotational_acc_lim': 0.6,
    })
    params('velocity_smoother').update({
        'feedback': 'OPEN_LOOP', 'odom_topic': '/odom',
        'max_velocity': [0.06, 0.0, 0.4], 'min_velocity': [-0.04, 0.0, -0.4],
        'max_accel': [0.15, 0.0, 0.6], 'max_decel': [-0.2, 0.0, -0.6],
        'deadband_velocity': [0.0, 0.0, 0.0], 'velocity_timeout': 0.3,
    })
    return config


def build_rviz(default):
    config = deepcopy(default)
    manager = config['Visualization Manager']
    manager['Global Options']['Fixed Frame'] = 'map'
    def visit(items):
        for display in items:
            kind = display.get('Class', '')
            if kind == 'rviz_default_plugins/RobotModel':
                display['Enabled'] = display['Value'] = False
            if kind == 'rviz_default_plugins/TF':
                display['Frames'] = {'All Enabled': False,
                                     'base_link': {'Value': True}}
                display['Show Names'] = True
                display['Marker Scale'] = 0.2
            if kind == 'rviz_default_plugins/Polygon':
                display['Enabled'] = display['Value'] = True
            if kind == 'rviz_default_plugins/PointCloud2':
                display['Enabled'] = display['Value'] = False
            if display.get('Name') == 'Downsampled Costmap':
                display['Enabled'] = display['Value'] = False
            if 'Displays' in display:
                visit(display['Displays'])
    visit(manager['Displays'])
    # Retain official Nav2 tools/panel; use an overhead view for this 2-D robot.
    manager['Views']['Current'] = {
        'Class': 'rviz_default_plugins/TopDownOrtho',
        'Name': 'Current View', 'Target Frame': '<Fixed Frame>',
        'Scale': 90.0, 'Angle': 0.0, 'X': 0.0, 'Y': 0.0,
        'Near Clip Distance': 0.01,
    }
    return config


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', default=str(Path.home() / 'jetbot_slam_ws/maps/jetbot_room_pose_test.yaml'))
    parser.add_argument('--robot-radius', type=float, default=0.13)
    args = parser.parse_args()
    if not math.isfinite(args.robot_radius) or not 0.05 <= args.robot_radius <= 0.5:
        parser.error('robot-radius must be 0.05..0.5 metres')
    if os.environ.get('ROS_DISTRO') != 'humble':
        raise RuntimeError('First run: source /opt/ros/humble/setup.bash')
    from ament_index_python.packages import get_package_share_directory
    share = Path(get_package_share_directory('nav2_bringup'))
    map_path = Path(args.map).expanduser().resolve()
    metadata = yaml.safe_load(map_path.read_text())
    image = Path(metadata['image'])
    if not image.is_absolute():
        image = map_path.parent / image
    if not image.is_file():
        raise FileNotFoundError(f'Map image not found: {image}')
    default = yaml.safe_load((share / 'params/nav2_params.yaml').read_text())
    rviz = yaml.safe_load((share / 'rviz/nav2_default_view.rviz').read_text())
    output = Path.home() / 'jetbot_slam_ws/config'
    output.mkdir(parents=True, exist_ok=True)
    for name, content in (
        ('jetbot_nav2.yaml', build_config(default, map_path, args.robot_radius)),
        ('jetbot_nav2.rviz', build_rviz(rviz)),
    ):
        destination = output / name
        if destination.exists():
            shutil.copy2(destination, str(destination) + datetime.now().strftime('.%Y%m%d_%H%M%S.bak'))
        text = yaml.safe_dump(content, sort_keys=False)
        yaml.safe_load(text)
        destination.write_text(text)
        print('CREATED:', destination)
    print('Map:', map_path)
    print(f'Robot radius estimate: {args.robot_radius:.2f}m + padding 0.01m; verify in Webots.')
    print('STOP standalone avoidance, teleop and mapping SLAM before Nav2 AMCL bringup.')
    print('KEEP Webots simulation/driver running. No robot motion was started by this script.')


if __name__ == '__main__':
    main()
