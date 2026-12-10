from launch import LaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration
from launch_ros.substitutions import FindPackageShare
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, AppendEnvironmentVariable, SetEnvironmentVariable
from launch_ros.actions import Node

def generate_launch_description():
    ros_gz_sim = FindPackageShare('ros_gz_sim')
    campus_sim = FindPackageShare('campus_sim')

    ENV_VARIABLES = [
        AppendEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=PathJoinSubstitution([campus_sim, 'worlds'])
        ),

        AppendEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=PathJoinSubstitution([campus_sim, 'models'])
        ),

        # Forcing X11 when Wayland fails
        SetEnvironmentVariable(
            name="QT_QPA_PLATFORM",
            value="xcb"
        )
    ]

    world_arg = DeclareLaunchArgument(
        name="world",
        default_value="campus",
        description="SDF File"
    )

    world_path = PathJoinSubstitution([
        campus_sim,
        'worlds',
        LaunchConfiguration('world'),
        [LaunchConfiguration('world'), '.sdf']
    ])

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        output='screen',
        parameters=[{'use_sim_time': True}],
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/actors/poses@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V'
        ]
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([ros_gz_sim, 'launch', 'gz_sim.launch.py'])
        ),
        launch_arguments={
            'gz_args': ['-r -v 1 --render-engine ogre2 ', world_path]
        }.items()
    )

    return LaunchDescription(
        ENV_VARIABLES + [
            world_arg,
            clock_bridge,
            gz_sim
        ]
    )
