from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1. Start Camera
        Node(
            package='autonomous_robot',
            executable='camera_node',
            name='camera'
        ),
        
        # 2. Start Image Processing (The Eyes)
        Node(
            package='autonomous_robot',
            executable='image_processing_node',
            name='image_processor',
            parameters=[{'threshold_val': 200}] # Adjust this if lane not found!
        ),
        
        # 3. Start Controller (The Driver)
        Node(
            package='autonomous_robot',
            executable='robot_controller_node',
            name='controller',
            parameters=[
                {'kp': 0.005},       # Steering Sensitivity
                {'forward_speed': 0.3} # Speed (Start slow!)
            ]
        )
    ])