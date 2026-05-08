import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def _launch_setup(context):
    config_path = LaunchConfiguration('config_path').perform(context)
    bag_path = LaunchConfiguration('bag_path').perform(context)
    gt_topic = LaunchConfiguration('gt_topic').perform(context)
    gt_type = LaunchConfiguration('gt_type').perform(context)
    compare_topic = LaunchConfiguration('compare_topic').perform(context)
    compare_label = LaunchConfiguration('compare_label').perform(context)
    namespace = LaunchConfiguration('namespace').perform(context)
    drone_id = LaunchConfiguration('drone_id').perform(context)

    # Namespace each drone's estimator so topics don't collide in a swarm:
    # /drone_<id>/<namespace>/...
    full_namespace = f'drone_{drone_id}/{namespace}' if drone_id else namespace
    plot_output_path = '/workspace/src/plot_ov_gt.png'

    return [
        ExecuteProcess(
            cmd=['ros2', 'bag', 'play', bag_path],
            output='screen',
        ),
        Node(
            package='ov_msckf',
            executable='run_subscribe_msckf',
            namespace=full_namespace,
            output='log',
            parameters=[
                {'use_sim_time': True},
                {'config_path': config_path},
            ],
        ),
        Node(
            package='openvins_aas_bridge',
            executable='plot_error',
            namespace=full_namespace,
            output='screen',
            parameters=[
                {'ov_topic': f'/{full_namespace}/odomimu'},
                {'gt_topic': gt_topic},
                {'gt_type': gt_type},
                {'compare_topic': compare_topic},
                {'compare_label': compare_label},
                {'output_path': plot_output_path},
            ],
        ),
    ]

def generate_launch_description() -> LaunchDescription:
    ov_msckf_share = get_package_share_directory('ov_msckf')
    default_config = os.path.join(ov_msckf_share, 'config', 'euroc_mav', 'estimator_config.yaml')
    default_bag_path = '/workspace/src/datasets/euroc_mav/vicon_room1/V1_01_easy/V1_01_easy_ros2/V1_01_easy_ros2.db3'
    default_gt_topic = '/vicon/firefly_sbx/firefly_sbx'

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'config_path',
                default_value=default_config,
                description='Absolute path to OpenVINS estimator_config.yaml',
            ),
            DeclareLaunchArgument(
                'bag_path',
                default_value=default_bag_path,
                description='Absolute path to ROS2 bag file or directory to play.',
            ),
            DeclareLaunchArgument(
                'namespace',
                default_value='ov_msckf',
                description='Inner namespace for the ov_msckf node (per-drone).',
            ),
            DeclareLaunchArgument(
                'gt_topic',
                default_value=default_gt_topic,
                description='Ground-truth topic for plotting.',
            ),
            DeclareLaunchArgument(
                'gt_type',
                default_value='transform_stamped',
                description='Ground-truth message type: odometry or transform_stamped.',
            ),
            DeclareLaunchArgument(
                'compare_topic',
                default_value='',
                description='Optional comparator odom topic (empty disables comparator plot).',
            ),
            DeclareLaunchArgument(
                'compare_label',
                default_value='',
                description='Label used for comparator odom in plot legend.',
            ),
            DeclareLaunchArgument(
                'drone_id',
                default_value='1',
                description=(
                    'Drone id, used to prefix the estimator namespace as '
                    'drone_<id>/<namespace> so multiple drones do not collide.'
                ),
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
