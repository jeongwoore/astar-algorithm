from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    turtlesim_room1 = Node(
        package='turtlesim',
        executable='turtlesim_node',
        namespace='room1',
        name='turtlesim',
        output='screen'이 파란색이므로 파라미터 설정 안 함
    )

    turtlesim_room2 = Node(
        package='turtlesim',
        executable='turtlesim_node',
        namespace='room2',
        name='turtlesim',
        output='screen',
        parameters=[
            {'background_r': 255},
            {'background_g': 255},
            {'background_b': 0},
        ]
    )
    
    circle_node = Node(
        package='my_turtle_pkg',
        executable='circle_node',
        name='circle_driver',
        output='screen',
        remappings=[('/cmd_vel', '/room2/turtle1/cmd_vel')]
    )

    return LaunchDescription([
        turtlesim_room1,
        turtlesim_room2,
        circle_node
    ])
