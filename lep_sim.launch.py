import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    pkg_clover2_sim = get_package_share_directory("clover2_sim")

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_clover2_sim, "launch", "sim.launch.py")),
        launch_arguments={"world": "lep_world"}.items(),
    )

    return LaunchDescription([sim])
