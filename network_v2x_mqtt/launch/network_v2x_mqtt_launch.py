# Copyright (C) 2026 LEIDOS.
#
# Licensed under the Apache License, Version 2.0 (the "License"); you may not
# use this file except in compliance with the License. You may obtain a copy of
# the License at
#
#   http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
# WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied. See the
# License for the specific language governing permissions and limitations under
# the License.

import os

from ament_index_python import get_package_share_directory
from carma_ros2_utils.launch.get_current_namespace import GetCurrentNamespace
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch the network_v2x_mqtt_node, optionally alongside carma_cloud_client."""
    default_param_file = os.path.join(
        get_package_share_directory('network_v2x_mqtt'), 'config', 'params.yaml'
    )

    param_file_arg = DeclareLaunchArgument(
        name='param_file',
        default_value=default_param_file,
        description='Path to YAML parameter file for network_v2x_mqtt_node',
    )

    include_carma_cloud_client_arg = DeclareLaunchArgument(
        name='include_carma_cloud_client',
        default_value='False',
        description='If True, also launch carma_cloud_client_launch.py',
    )

    container = ComposableNodeContainer(
        package='carma_ros2_utils',
        name='network_v2x_mqtt_container',
        namespace=GetCurrentNamespace(),
        executable='carma_component_container_mt',
        composable_node_descriptions=[
            ComposableNode(
                package='network_v2x_mqtt',
                plugin='network_v2x_mqtt::NetworkV2xMqttNode',
                name='network_v2x_mqtt_node',
                extra_arguments=[
                    {'use_intra_process_comms': True},
                ],
                parameters=[LaunchConfiguration('param_file')],
            ),
        ],
    )

    carma_cloud_client_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('carma_cloud_client'),
                'launch',
                'carma_cloud_client_launch.py',
            ])
        ),
        condition=IfCondition(LaunchConfiguration('include_carma_cloud_client')),
    )

    return LaunchDescription([
        param_file_arg,
        include_carma_cloud_client_arg,
        container,
        carma_cloud_client_launch,
    ])