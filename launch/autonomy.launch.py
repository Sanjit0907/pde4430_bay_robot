"""autonomy.launch.py - the robot delivers all three objects by itself.

    ros2 launch pde4430_bay_robot sim.launch.py          (world + robot, ogre2)
    ros2 launch pde4430_bay_robot autonomy.launch.py     (then this)

Nodes started
    bay_detector     LiDAR: the bay's walls -> /bay/opening (odom)
    strip_detector   camera: the yellow strip -> /bay_strip/pose (odom)
    object_detector  camera: the three objects by colour -> /objects/<name> (odom)
    mission          plans, drives, picks up and delivers (see mission.py)

Follow it with:  ros2 topic echo /mission/state
Only some objects:  ros2 launch pde4430_bay_robot autonomy.launch.py order:=small_sphere,cylinder
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim = {'use_sim_time': True}
    return LaunchDescription([
        DeclareLaunchArgument('order', default_value='large_sphere,small_sphere,cylinder',
                              description='objects to deliver, in order (comma-separated)'),
        Node(package='pde4430_bay_robot', executable='bay_detector',
             parameters=[sim], output='screen'),
        Node(package='pde4430_bay_robot', executable='strip_detector',
             parameters=[sim, {'output_frame': 'odom'}], output='screen'),
        Node(package='pde4430_bay_robot', executable='object_detector',
             parameters=[sim], output='screen'),
        Node(package='pde4430_bay_robot', executable='mission',
             parameters=[sim, {'order': LaunchConfiguration('order')}], output='screen'),
    ])
