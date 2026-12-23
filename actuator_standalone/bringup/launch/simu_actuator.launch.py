from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Initialize Arguments
    gui = LaunchConfiguration("gui")
    use_sim_time = LaunchConfiguration("use_sim_time", default=True)
    # Declare arguments
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            "gui",
            default_value="true",
            description="Start RViz2 automatically with this launch file.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_sim_time",
            default_value=use_sim_time,
            description="If true, use simulated clock",
        )
    )

    ignition_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare("ros_gz_sim"), "/launch/gz_sim.launch.py"]
        ),
        launch_arguments={
            "gz_args": [
                # Change physics engine plugin otherwise there is error while creating mimic constraint
                "-r -s -v4 empty.sdf --physics-engine gz-physics-bullet-featherstone-plugin"
            ],
            "on_exit_shutdown": "true",
        }.items(),
    )

    ignition_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare("ros_gz_sim"), "/launch/gz_sim.launch.py"]
        ),
        launch_arguments={"gz_args": "-g -v4 "}.items(),
    )


    rviz_config_file = PathJoinSubstitution(
        [
            FindPackageShare("ros2_control_actuator"),
            "description/rviz",
            "view_actuator.rviz",
        ]
    )

    node_robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            # Use xacro to get URDF
            {
                "robot_description": ParameterValue(
                   Command(
                       [
                           PathJoinSubstitution([FindExecutable(name="xacro")]),
                           " ",
                               PathJoinSubstitution(                                   [
                                   FindPackageShare("ros2_control_actuator"),
                                   "description/urdf",
                                   "actuator.urdf.xacro",
                               ]
                            ),
                            " ",
                            "use_ignition:=true",
                       ]
                   ),
                   value_type=str,
                )
           },
           {"use_sim_time": use_sim_time},
       ],
   )

    gz_spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic",
            "/robot_description",
            "-name",
            "actuator",
            "-allow_renaming",
            "true",
        ],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
        ],
    )

    actuator_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "forward_position_controller",
            "--controller-manager",
            "/controller_manager",
        ],
    )

    joint_controller_node = Node(
        package="ros2_control_actuator",
        executable="joint_controller",
        output="screen",
    )

    joy_node = Node(
        package="joy",
        executable="joy_node",
        output="screen",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        condition=IfCondition(gui),
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"
        ],
        output="screen",
    )

    # Declare GUI controller node
    gui_control_node = Node(
        package="explorer_user_interfaces",
        executable="rqt_actuatorcontrol",
    )

    delayed_rviz = TimerAction(period=5.0, actions=[rviz_node])

    register_event_handler = []
    register_event_handler.append(
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=gz_spawn_entity,
                on_exit=[joint_state_broadcaster_spawner],
            )
        )
    )
    register_event_handler.append(
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_broadcaster_spawner,
                on_exit=[actuator_controller_spawner],
            )
        )
    )
    register_event_handler.append(
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=actuator_controller_spawner,
                on_exit=[joint_controller_node],
            )
        )
    )
    register_event_handler.append(
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=actuator_controller_spawner,
                on_exit=[delayed_rviz],
            )
        )
    )

    nodes = [
        ignition_server,
        ignition_client,
        node_robot_state_publisher,
        gz_spawn_entity,
        joy_node,
        gui_control_node,
        clock_bridge,
    ]

    return LaunchDescription(declared_arguments + nodes + register_event_handler)
