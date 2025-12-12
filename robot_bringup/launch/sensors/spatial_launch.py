# Copyright 2019 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Launch a Phidgets spatial in a component container."""

import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    """Generate launch description with multiple components."""

    params = {
        # optional param use_orientation, default is false
        'use_orientation': True,

        # optional param spatial_algorithm, default is 'ahrs'
        'spatial_algorithm': 'ahrs',

        # optional ahrs parameters
        'ahrs_angular_velocity_threshold': 1.0,
        'ahrs_angular_velocity_delta_threshold': 0.1,
        'ahrs_acceleration_threshold': 0.1,
        'ahrs_mag_time': 10.0,
        'ahrs_accel_time': 10.0,
        'ahrs_bias_time': 1.25,

        # optional param algorithm_magnetometer_gain, default is 0.005
        # WARNING: do not set on PhidgetSpatial MOT0110 onwards (not supported)!
        # 'algorithm_magnetometer_gain': 0.005,

        # optional param heating_enabled, not modified by default
        'heating_enabled': False,
        
        # imu calibration parameters
        'cc_mag_field': 1.00000, 
        'cc_offset0': 0.011955, 
        'cc_offset1': 0.03931, 
        'cc_offset2': 0.00000, 
        'cc_gain0': 1.82901, 
        'cc_gain1': 1.61681, 
        'cc_gain2': 1.72291, 
        'cc_t0': 0.03368, 
        'cc_t1': 0.00000, 
        'cc_t2': 0.04808, 
        'cc_t3': 0.00000, 
        'cc_t4': 0.00000, 
        'cc_t5': 0.00000
    }

    container = ComposableNodeContainer(
            name='phidget_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[
                ComposableNode(
                    package='phidgets_spatial',
                    plugin='phidgets::SpatialRosI',
                    name='phidgets_spatial',
                    parameters=[params]),
            ],
            output='both',
    )

    return launch.LaunchDescription([container])
