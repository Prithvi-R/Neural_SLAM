import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    package_name = 'pseudo_rgbd_slam'
    
    # Locate workspace root dynamically by walking up from the package share directory
    pkg_share_dir = get_package_share_directory(package_name)
    workspace_dir = os.path.abspath(os.path.join(pkg_share_dir, '..', '..', '..', '..'))
    curr = pkg_share_dir
    while curr != os.path.dirname(curr):
        if os.path.exists(os.path.join(curr, 'install_deps.sh')) or os.path.exists(os.path.join(curr, 'src', 'pseudo_rgbd_slam')):
            workspace_dir = curr
            break
        curr = os.path.dirname(curr)

    # Node A: Broadcaster (Python)
    broadcaster_node = Node(
        package=package_name,
        executable='image_broadcaster_node.py',
        name='image_broadcaster_node',
        output='screen',
        parameters=[{
            'dataset_path': os.path.join(workspace_dir, 'data', 'rgbd_dataset_freiburg1_desk'),
            'loop': False
        }]
    )

    # Node B: Depth Estimator (Python)
    depth_estimator_node = Node(
        package=package_name,
        executable='depth_estimator_node.py',
        name='depth_estimator_node',
        output='screen',
        parameters=[{
            'use_gpu': True
        }]
    )

    # Node C: Pseudo SLAM (C++)
    # Let's locate settings_file relative to installation share dir
    settings_file_path = os.path.join(pkg_share_dir, 'config', 'TUM1.yaml')
    
    slam_node = Node(
        package=package_name,
        executable='pseudo_slam_node',
        name='pseudo_slam_node',
        output='screen',
        parameters=[{
            'vocab_file': os.path.join(workspace_dir, 'deps', 'ORB_SLAM2', 'Vocabulary', 'ORBvoc.txt'),
            'settings_file': settings_file_path,
            'use_viewer': True
        }]
    )

    # RViz2 Node
    rviz_config_path = os.path.join(pkg_share_dir, 'config', 'slam_config.rviz')
    
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path],
        output='screen'
    )

    # Live Viewer Node
    viewer_node = Node(
        package=package_name,
        executable='viewer_node.py',
        name='live_viewer_node',
        output='screen'
    )

    return LaunchDescription([
        broadcaster_node,
        depth_estimator_node,
        slam_node,
        viewer_node,
        rviz_node
    ])
