import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description( ):
  cfg = os.path.join( get_package_share_directory( 'baxter_vision' ), 'config', 'vision.yaml' )
  return LaunchDescription( [
    Node( package='baxter_vision', executable='vision_node', output='screen', parameters=[cfg] ),
  ] )
# end def
