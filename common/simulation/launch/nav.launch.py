import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Start pose (x, y, yaw) of TIAGo in each world, and whether it is teleported there.
# tiago_gazebo always spawns TIAGo at the Gazebo world origin.
# - robocup: the map was built in the Gazebo world frame, so TIAGo is teleported to the
#   start pose and AMCL is given the same pose. Needs the world's gazebo_ros_state plugin.
# - house: TIAGo stays at the world origin, which is this pose in the house map
#   (lasr_person_following's sim tests rely on it as map <- world).
START_POSES = {
    "robocup": {"pose": (2.37254, -0.9725, -0.1406), "teleport": True},
    "house": {"pose": (9.151, -6.340, 2.204), "teleport": False},
}


def launch_setup(context):
    pkg_sim = get_package_share_directory("simulation")
    world = LaunchConfiguration("world").perform(context)
    nav_params = LaunchConfiguration("nav_params").perform(context)
    sim_time = {"use_sim_time": True}

    if world not in START_POSES:
        raise RuntimeError(
            f"nav.launch.py: unknown world '{world}', expected one of {list(START_POSES)}"
        )
    (x, y, yaw), teleport = START_POSES[world]["pose"], START_POSES[world]["teleport"]
    qz, qw = round(math.sin(yaw / 2), 6), round(math.cos(yaw / 2), 6)

    # 1. The simulation: Gazebo, TIAGo and MoveIt
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_sim, "launch", "sim.launch.py")),
        launch_arguments={"world": world}.items(),
    )

    # 2. Wait until TIAGo is ready for navigation: its controllers are up, its arm is
    # tucked (PAL's arm_tucker node has finished) and its lidar is publishing.
    # Moving or navigating before that is what makes it fall or flail its arm.
    sim_ready = ExecuteProcess(
        cmd=[
            "bash",
            "-c",
            "timeout 120 bash -c 'until ros2 node list 2>/dev/null | grep -q /arm_tucker; do sleep 1; done'; "
            "while ros2 node list 2>/dev/null | grep -q /arm_tucker; do sleep 1; done; "
            "ros2 topic echo --once --qos-reliability best_effort /scan_raw",
        ],
        output="log",
    )

    def nav2(package, name, remappings=None):
        return Node(
            package=package,
            executable=name,
            name=name,
            output="screen",
            parameters=[nav_params, sim_time],
            remappings=remappings,
        )

    def lifecycle_manager(name, node_names):
        return Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name=name,
            output="screen",
            parameters=[sim_time, {"autostart": True}, {"node_names": node_names}],
        )

    localisation = [
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[
                {"yaml_filename": os.path.join(pkg_sim, "maps", f"{world}.yaml")},
                sim_time,
            ],
        ),
        nav2("nav2_amcl", "amcl"),
        lifecycle_manager("lifecycle_manager_localization", ["map_server", "amcl"]),
    ]

    navigation = [
        nav2("nav2_controller", "controller_server", [("cmd_vel", "cmd_vel_nav")]),
        nav2("nav2_smoother", "smoother_server"),
        nav2("nav2_planner", "planner_server"),
        nav2("nav2_behaviors", "behavior_server"),
        nav2("nav2_bt_navigator", "bt_navigator"),
        nav2("nav2_waypoint_follower", "waypoint_follower"),
        nav2(
            "nav2_velocity_smoother",
            "velocity_smoother",
            [("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "cmd_vel")],
        ),
        lifecycle_manager(
            "lifecycle_manager_navigation",
            [
                "controller_server",
                "smoother_server",
                "planner_server",
                "behavior_server",
                "bt_navigator",
                "waypoint_follower",
                "velocity_smoother",
            ],
        ),
    ]

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", os.path.join(pkg_sim, "config", "mapping.rviz")],
        parameters=[sim_time],
        output="screen",
    )

    teleport_msg = (
        f"{{state: {{name: tiago, reference_frame: world, pose: {{"
        f"position: {{x: {x}, y: {y}, z: 0.01}}, "
        f"orientation: {{x: 0.0, y: 0.0, z: {qz}, w: {qw}}}}}}}}}"
    )
    initial_pose_msg = (
        '{"header": {"frame_id": "map"}, "pose": {"pose": {'
        f'"position": {{"x": {x}, "y": {y}, "z": 0.0}}, '
        f'"orientation": {{"x": 0.0, "y": 0.0, "z": {qz}, "w": {qw}}}'
        '}, "covariance": [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.068]}}'
    )
    # 3. Teleport TIAGo to its start pose (retrying until Gazebo's service answers)
    place_robot = ExecuteProcess(
        cmd=[
            "bash",
            "-c",
            "until ros2 service call /gazebo/set_entity_state "
            f"gazebo_msgs/srv/SetEntityState '{teleport_msg}' | grep -q 'success=True'; "
            "do sleep 2; done",
        ],
        output="screen",
    )

    # 5. Give AMCL the start pose once it is active
    initial_pose = ExecuteProcess(
        cmd=[
            "bash",
            "-c",
            "until ros2 lifecycle get /amcl 2>/dev/null | grep -q '^active'; do sleep 1; done; "
            "ros2 topic pub -r 1 -t 5 /initialpose "
            f"geometry_msgs/msg/PoseWithCovarianceStamped '{initial_pose_msg}'",
        ],
        output="screen",
    )

    # sim -> sim_ready -> [place_robot] -> navigation (4) + initial_pose (5)
    start_nav = [*localisation, *navigation, rviz, initial_pose]
    if teleport:
        chain = [
            RegisterEventHandler(
                OnProcessExit(target_action=sim_ready, on_exit=[place_robot])
            ),
            RegisterEventHandler(
                OnProcessExit(target_action=place_robot, on_exit=start_nav)
            ),
        ]
    else:
        chain = [
            RegisterEventHandler(
                OnProcessExit(target_action=sim_ready, on_exit=start_nav)
            ),
        ]
    return [sim, sim_ready, *chain]


def generate_launch_description():
    pkg_sim = get_package_share_directory("simulation")
    return LaunchDescription(
        [
            # world:=<name> loads worlds/<name>.world and the matching maps/<name>.yaml
            DeclareLaunchArgument(
                "world",
                default_value="robocup",
                description="World and map name in worlds/ and maps/ without extension (robocup or house)",
            ),
            DeclareLaunchArgument(
                "nav_params",
                default_value=os.path.join(
                    pkg_sim, "config", "nav2_params_scan_raw.yaml"
                ),
                description="Nav2 / AMCL parameter file",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
