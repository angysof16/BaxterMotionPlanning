import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from xacro import process_file

ARGUMENTS = [
  DeclareLaunchArgument(
    "use_rviz",
    default_value="true",
    description="Launch RViz with MoveIt plugin",
  ),
]


def load_yaml( package_name, file_path ):
  pkg = get_package_share_directory( package_name )
  abs_path = os.path.join( pkg, file_path )
  with open( abs_path, "r" ) as f:
    return yaml.safe_load( f )
# end def

def get_robot_description( ):
  pkg_urdf = get_package_share_directory( "baxter_description" )
  candidates = [
    "urdf/baxter_standalone.urdf.xacro",
    "urdf/robots/baxter_standalone.urdf.xacro",
  ]
  for rel in candidates:
    urdf_path = os.path.join( pkg_urdf, rel )
    if os.path.exists( urdf_path ):
      break
  else:
    raise FileNotFoundError( f"No se encontro el xacro standalone en {pkg_urdf}" )
  robot_desc = process_file( urdf_path, mappings={} ).toprettyxml( indent="  " )
  robot_desc = robot_desc.replace( "package://baxter_description/", f"file://{pkg_urdf}/" )
  return robot_desc
# end def


def generate_launch_description( ):
  ld = LaunchDescription( ARGUMENTS )
  use_sim_time = { "use_sim_time": False }

  pkg_moveit = get_package_share_directory( "baxter_moveit_config" )

  robot_description = { "robot_description": get_robot_description( ) }
  robot_description_semantic = {
    "robot_description_semantic": open(
      os.path.join( pkg_moveit, "config", "baxter.srdf" )
    ).read( )
  }
  kinematics_yaml = {
    "robot_description_kinematics": load_yaml( "baxter_moveit_config", "config/kinematics.yaml" )
  }
  ompl_planning_yaml = load_yaml( "baxter_moveit_config", "config/ompl_planning.yaml" )
  joint_limits_yaml = load_yaml( "baxter_moveit_config", "config/joint_limits.yaml" )
  pilz_cartesian_limits_yaml = load_yaml( "baxter_moveit_config", "config/pilz_cartesian_limits.yaml" )
  moveit_controllers_yaml = load_yaml( "baxter_moveit_config", "config/moveit_controllers_real.yaml" )

  planning_pipelines = {
    "planning_pipelines": [ "ompl" ],
    "default_planning_pipeline": "ompl",
    "ompl": ompl_planning_yaml,
  }

  trajectory_execution = {
    "trajectory_execution.allowed_execution_duration_scaling": 2.0,
    "trajectory_execution.allowed_goal_duration_margin": 2.0,
    "trajectory_execution.allowed_start_tolerance": 0.05,
  }

  move_group_params = [
    robot_description,
    robot_description_semantic,
    kinematics_yaml,
    planning_pipelines,
    trajectory_execution,
    joint_limits_yaml,
    pilz_cartesian_limits_yaml,
    moveit_controllers_yaml,
    use_sim_time,
  ]

  # TF a partir de /joint_states que publica baxter_bridge
  rsp_node = Node(
    package="robot_state_publisher",
    executable="robot_state_publisher",
    output="screen",
    parameters=[ robot_description, use_sim_time ],
  )
  ld.add_action( rsp_node )

  move_group_node = Node(
    package="moveit_ros_move_group",
    executable="move_group",
    output="screen",
    parameters=move_group_params,
  )
  ld.add_action( TimerAction( period=3.0, actions=[ move_group_node ] ) )

  rviz_config = os.path.join( pkg_moveit, "rviz", "moveit.rviz" )
  rviz_node = Node(
    package="rviz2",
    executable="rviz2",
    name="rviz2",
    output="screen",
    arguments=[ "-d", rviz_config ],
    parameters=[
      robot_description,
      robot_description_semantic,
      kinematics_yaml,
      planning_pipelines,
      joint_limits_yaml,
      use_sim_time,
    ],
    condition=IfCondition( LaunchConfiguration( "use_rviz" ) ),
  )
  ld.add_action( TimerAction( period=4.0, actions=[ rviz_node ] ) )

  move_arm_server = Node(
    package="baxter_arm_action",
    executable="move_arm_server.py",
    name="move_arm_server",
    output="screen",
    parameters=[ use_sim_time ],
  )
  ld.add_action( TimerAction( period=8.0, actions=[ move_arm_server ] ) )

  return ld
# end def
