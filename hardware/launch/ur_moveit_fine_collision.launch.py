"""ur_moveit_config's ur_moveit.launch.py with ONE extra OMPL parameter.

OPTIONAL planning-side change (no driver/controller change).  The stock Jazzy
ur_moveit_config sets no `longest_valid_segment_fraction` for ur_manipulator,
so OMPL's default 0.01 applies.  OMPL multiplies it by the joint-space maximum
extent (UR5: 4pi+4pi+2pi+3*4pi = 22pi ~ 69.1 rad, L1), i.e. edges are
collision-checked only every ~0.69 joint-rad during planning and path
simplification.  That is far coarser than a 5.5 cm virtual box, so OMPL
produces shortcuts through the box that move_group's ValidateSolution (or the
runner's dense check) then rejects.  0.0005 -> ~0.035 joint-rad.

Verify after launch (must print 0.0005):
  ros2 param get /move_group ompl.ur_manipulator.longest_valid_segment_fraction
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import SetParameter
from launch_ros.substitutions import FindPackageShare

LONGEST_VALID_SEGMENT_FRACTION = 0.0005


def generate_launch_description():
    return LaunchDescription([
        # Top level (not inside a scoped group): ur_moveit.launch.py starts
        # move_group from an OnProcessExit event handler, after any group scope
        # would already have been popped.
        SetParameter(name='ompl.ur_manipulator.longest_valid_segment_fraction',
                     value=LONGEST_VALID_SEGMENT_FRACTION),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('ur_moveit_config'), 'launch', 'ur_moveit.launch.py'])),
            launch_arguments={'ur_type': 'ur5', 'launch_rviz': 'true',
                              'launch_servo': 'false'}.items()),
    ])
