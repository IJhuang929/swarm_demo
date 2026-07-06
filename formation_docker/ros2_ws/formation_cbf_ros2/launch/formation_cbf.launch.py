from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    self_name = LaunchConfiguration('self_name')
    role = LaunchConfiguration('role')
    leader_name = LaunchConfiguration('leader_name')

    return LaunchDescription([
        DeclareLaunchArgument('self_name', default_value='MAV2',
                               description='This drone\'s name, e.g. MAV2'),
        DeclareLaunchArgument('role', default_value='follower',
                               description='leader | follower'),
        DeclareLaunchArgument('leader_name', default_value='MAV1'),
        DeclareLaunchArgument('drone_names', default_value='[MAV1, MAV2, MAV3]'),
        DeclareLaunchArgument('formation_slot_offset', default_value='[-2.0, 1.5, 0.0]',
                               description='body-frame [x,y,z] offset from leader, meters. '
                                            'z here is where you set an INTENTIONAL leader/'
                                            'follower altitude difference, if you want one.'),
        # Per-drone airframe specs, index-aligned with drone_names above.
        # Defaults assume [MAV1(250-class,leader), MAV2(450), MAV3(450)].
        DeclareLaunchArgument('drone_prop_radii_m', default_value='[0.09, 0.13, 0.13]',
                               description='propeller tip-to-center radius per drone, meters'),
        DeclareLaunchArgument('drone_prop_plane_z_offsets_m', default_value='[0.0, 0.0, 0.0]',
                               description='TODO: measure and fill in -- vertical offset from '
                                            'each drone\'s mocap marker cluster DOWN TO its '
                                            'propeller plane (NED, down-positive), per drone'),
        DeclareLaunchArgument('safety_margin_m', default_value='0.5',
                               description='extra buffer beyond combined prop radii: mocap '
                                            'jitter + control latency + engineering margin'),
        DeclareLaunchArgument('vertical_safety_multiplier', default_value='1.4',
                               description='vertical envelope = horizontal envelope * this '
                                            '(>1: downwash needs more clearance than pure geometry)'),
        DeclareLaunchArgument('cbf_alpha', default_value='2.0'),
        DeclareLaunchArgument('max_speed_mps', default_value='2.0'),
        DeclareLaunchArgument('pose_timeout_ms', default_value='300'),
        DeclareLaunchArgument('control_rate_hz', default_value='20.0'),

        Node(
            package='formation_cbf_ros2',
            executable='formation_cbf_node',
            name='formation_cbf_node',
            namespace=self_name,
            output='screen',
            parameters=[{
                'self_name': self_name,
                'role': role,
                'leader_name': leader_name,
                'drone_names': LaunchConfiguration('drone_names'),
                'formation_slot_offset': LaunchConfiguration('formation_slot_offset'),
                'drone_prop_radii_m': LaunchConfiguration('drone_prop_radii_m'),
                'drone_prop_plane_z_offsets_m': LaunchConfiguration('drone_prop_plane_z_offsets_m'),
                'safety_margin_m': LaunchConfiguration('safety_margin_m'),
                'vertical_safety_multiplier': LaunchConfiguration('vertical_safety_multiplier'),
                'cbf_alpha': LaunchConfiguration('cbf_alpha'),
                'max_speed_mps': LaunchConfiguration('max_speed_mps'),
                'pose_timeout_ms': LaunchConfiguration('pose_timeout_ms'),
                'control_rate_hz': LaunchConfiguration('control_rate_hz'),
            }],
        ),
    ])
