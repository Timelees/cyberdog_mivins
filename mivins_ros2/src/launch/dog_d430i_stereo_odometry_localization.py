# Copyright (c) 2023 Beijing Xiaomi Mobile Software Co., Ltd. All rights reserved.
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

import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
#from convert_calibration import ConvertCalibration

sys.path.append(os.path.abspath(os.path.dirname(__file__)))

from convert_calibration import ConvertCalibration
def generate_launch_description():
    calib_path = os.path.join(
        get_package_share_directory("vins"), "param/d430/realsense_stereo_d430_new.yaml"
    )
    config_file = os.path.join(
        get_package_share_directory("vins"),
        "param/d430/realsense_vio_stereo_localization.yaml",
    )

    calib_dir = "/params/camera/calibration"
    calib_converted = os.path.join(
        get_package_share_directory("vins"),
        "param/d430/realsense_stereo_d430_mivins.yaml",
    )
    if ConvertCalibration(calib_dir, calib_converted):
        calib_path = calib_converted

    print(calib_path)
    namespace = LaunchConfiguration("namespace", default="")
    use_miloc = LaunchConfiguration("use_miloc", default="false")
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_miloc", default_value="false"),
            # launch a node
            Node(
                package="vins",
                executable="mivins_node",
                namespace=namespace,
                name="vinslocalization",
                output="screen",
                parameters=[
                    {"cam0_topic": "camera/infra1/image_rect_raw"},
                    {"cam1_topic": "camera/infra2/image_rect_raw"},
                    {"imu_topic": "camera/imu"},
                    {"odom_topic": "odom_out"},
                    {"status_topic": "motion_status"},
                    {"calib_file": calib_path},
                    {"config_file": config_file},
                    {"use_miloc": ParameterValue(use_miloc, value_type=bool)},
                    {"mode_type": 2},
                    {"mode_stable": 0},
                    {"reloc_waittime": 30},
                ],
            )
        ]
    )
