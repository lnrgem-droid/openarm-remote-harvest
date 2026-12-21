from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
def generate_launch_description():
    share = Path(get_package_share_directory('rc_chassis_control'))
    config = yaml.safe_load((share/'config/params.yaml').read_text(encoding='utf-8'))
    chassis = config['rc_chassis_control']['ros__parameters']
    lift = config['rc_can1_control']['ros__parameters']
    arguments = [
        DeclareLaunchArgument('start_can_driver', default_value='true'),
        DeclareLaunchArgument('enable_output', default_value=str(chassis['enable_output']).lower()),
        DeclareLaunchArgument('calibration_file', default_value=str(share/'config/calibration.json')),
    ]
    types = {'lift_enable_output': bool, 'lift_transport': str,
             'lift_can_interface': str, 'lift_node_id': int,
             'lift_distance_mm': float, 'lift_rpm': float}
    for key, kind in types.items():
        value = str(lift[key]).lower() if kind is bool else str(lift[key])
        arguments.append(DeclareLaunchArgument(key, default_value=value))
    lift_overrides = {key: ParameterValue(LaunchConfiguration(key), value_type=kind)
                      for key, kind in types.items()}
    lift_overrides['calibration_file'] = LaunchConfiguration('calibration_file')
    driver_share = Path(get_package_share_directory('yhs_can_control'))
    return LaunchDescription(arguments + [
        Node(package='yhs_can_control', executable='yhs_can_control_node',
             name='yhs_can_control_node', output='screen',
             condition=IfCondition(LaunchConfiguration('start_can_driver')),
             parameters=[str(driver_share/'params/cfg.yaml'),
                         {'can1_bridge_enabled': True,
                          'can1_tx_enabled': ParameterValue(LaunchConfiguration('lift_enable_output'), value_type=bool),
                          'can1_node_id': ParameterValue(LaunchConfiguration('lift_node_id'), value_type=int),
                          'receive_only': ParameterValue(PythonExpression(["'", LaunchConfiguration('enable_output'), "'.lower() != 'true'"]), value_type=bool)}]),
        Node(package='rc_chassis_control', executable='rc_chassis_control',
             name='rc_chassis_control', output='screen',
             parameters=[str(share/'config/params.yaml'),
                         {'enable_output': ParameterValue(LaunchConfiguration('enable_output'), value_type=bool),
                          'calibration_file': LaunchConfiguration('calibration_file')}]),
        Node(package='rc_chassis_control', executable='rc_can1_control',
             name='rc_can1_control', output='screen',
             parameters=[str(share/'config/params.yaml'), lift_overrides]),
    ])
