#!/usr/bin/env python3

"""
Launch file for the drone interceptor node (the leso guidance: observer stack + controller).
"""

import os
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _parse_extra_params(raw):
    """Parse "k=v,k=v" into a node parameter dict. Values are inferred: true/false -> bool,
    float syntax -> double, otherwise the raw string."""
    out = {}
    for item in raw.split(','):
        item = item.strip()
        if not item:
            continue
        if '=' not in item:
            raise RuntimeError(f"extra_params entry '{item}' is not key=value")
        k, v = item.split('=', 1)
        k, v = k.strip().strip("'\""), v.strip().strip("'\"")
        if v.lower() in ('true', 'false'):
            out[k] = (v.lower() == 'true')
        else:
            try:
                out[k] = float(v)
            except ValueError:
                out[k] = v
    return out


def _simulation_overrides(use_simulation):
    """Parameter overrides of a simulation launch (use_simulation:=true: what every ROS-harness
    entry point passes - prototype/run_scenario.sh, run_one.sh, the two-terminal recipe of
    ros2_sim_node.py). The harness publishes a bias-free IMU, and the profile's imu_bias is the
    real machine's accelerometer calibration (user rule 2026-12-07: zeros for the simulator, the
    calibrated vector for the vehicle): it must not be subtracted from a bias-free measurement.
    Applied after the profile file and ahead of extra_params (which cannot carry arrays)."""
    # Read with the rule launch_ros applies to the node's own copy of the flag (a YAML
    # boolean): a simulation never runs without the zeroing, and a value the node would
    # refuse ('1', which arrives as an int) is not mistaken for a simulation here either.
    try:
        simulation = yaml.safe_load(str(use_simulation).strip()) is True
    except yaml.YAMLError:
        simulation = False
    return {'imu_bias': [0.0, 0.0, 0.0]} if simulation else {}


def _launch_setup(context):
    extra_raw = LaunchConfiguration('extra_params').perform(context).strip()
    extra = _parse_extra_params(extra_raw) if extra_raw else {}
    simulation = _simulation_overrides(LaunchConfiguration('use_simulation').perform(context))

    interceptor_node = Node(
        package='drone_interceptor',
        executable='interceptor_node',
        name='interceptor_node',
        output='screen',
        parameters=[
            LaunchConfiguration('parameters'),
            *([simulation] if simulation else []),
            {'use_simulation': LaunchConfiguration('use_simulation')},
            {'radar.enable': LaunchConfiguration('use_radar')},
            {'radar.reintercept_enable': LaunchConfiguration('radar_reintercept_enable')},
        ] + ([extra] if extra else []),
        emulate_tty=True,
        arguments=['--ros-args', '--log-level', 'INFO']
    )
    return [interceptor_node]


def generate_launch_description():
    # Get the package directory
    pkg_dir = get_package_share_directory('drone_interceptor')

    # Path to the parameters file
    config_file = os.path.join(pkg_dir, 'config', 'interceptor_params.yaml')
    parameters_arg = DeclareLaunchArgument(
        'parameters',
        default_value=config_file,
        description='Interceptor parameters file (defaults to the packaged profile).'
    )

    # Declare a launch argument to switch between simulation and real mode. A simulation launch
    # also zeroes imu_bias (see _simulation_overrides).
    use_simulation_arg = DeclareLaunchArgument(
        'use_simulation',
        default_value='False',
        description='Set to True to run in simulation mode, False for real hardware.'
    )

    # Radar relay mid-course guidance (see the radar block in interceptor_params.yaml)
    use_radar_arg = DeclareLaunchArgument(
        'use_radar',
        default_value='False',
        description='Set to True to consume the radar relay feed for mid-course guidance.'
    )

    # Arbitrary node parameter overrides ("k=v,k=v"; float/bool/string inferred) applied AFTER
    # the yaml file — used by run_scenario.sh to raise the tilt caps to 95 deg for the dive/bench-rig
    # scenarios of the quaternion attitude layer.
    extra_params_arg = DeclareLaunchArgument(
        'extra_params',
        default_value='',
        description='Comma-separated node parameter overrides k=v (float/bool/string), '
                    'e.g. "physics.max_tilt_deg=95.0,physics.max_tilt_terminal_deg=95.0"')

    reintercept_arg = DeclareLaunchArgument(
        'radar_reintercept_enable',
        default_value='False',
        description='Override radar.reintercept_enable (re-engage radar after a terminal vision-loss miss).'
    )

    return LaunchDescription([
        parameters_arg,
        use_simulation_arg,
        reintercept_arg,
        use_radar_arg,
        extra_params_arg,
        OpaqueFunction(function=_launch_setup)
    ])
