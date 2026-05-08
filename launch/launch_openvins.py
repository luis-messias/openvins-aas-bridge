import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def _launch_setup(context):
    config_path = LaunchConfiguration('config_path').perform(context)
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
        Node(
            package='ov_msckf',
            executable='run_subscribe_msckf',
            namespace=full_namespace,
            output='screen',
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
    pkg = get_package_share_directory('openvins_aas_bridge')
    default_config = os.path.join(pkg, 'config', 'estimator_config.yaml')

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'config_path',
                default_value=default_config,
                description='Absolute path to OpenVINS estimator_config.yaml',
            ),
            DeclareLaunchArgument(
                'namespace',
                default_value='ov_msckf',
                description='Inner namespace for the ov_msckf node (per-drone).',
            ),
            DeclareLaunchArgument(
                'gt_topic',
                default_value='/gz_raw/ground_truth/odometry',
                description='Ground-truth topic for plotting.',
            ),
            DeclareLaunchArgument(
                'gt_type',
                default_value='odometry',
                description='Ground-truth message type: odometry or transform_stamped.',
            ),
            DeclareLaunchArgument(
                'compare_topic',
                default_value='/mavros/local_position/odom',
                description='Optional comparator odom topic (empty disables comparator plot).',
            ),
            DeclareLaunchArgument(
                'compare_label',
                default_value='MAVROS',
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
