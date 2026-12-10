import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, TimerAction, DeclareLaunchArgument
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    load_motions = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("skills"),
                "launch",
                "load_motions.launch.py",
            )
        )
    )

    sim = DeclareLaunchArgument("sim", default_value="False")
    yolo_service = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("lasr_vision_yolo"),
                "launch",
                "service_launch.xml",
            )
        ),
        launch_arguments={"sim": LaunchConfiguration("sim")}.items(),
    )

    # person tracker + Nav2 follower used by FollowPerson
    person_following = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("lasr_person_following"),
                "launch",
                "person_following.launch.py",
            )
        )
    )

    vlm = Node(
        package="lasr_vlm",
        executable="vlm_service",
        name="lasr_vlm_service",
        output="screen",
    )

    reid_service = Node(
        package="lasr_vision_reid",
        executable="service",
        name="lasr_vision_reid",
        output="screen",
    )

    llm_service = Node(
        package="lasr_llm", executable="hri_task_service", name="llm", output="screen"
    )

    eye_tracker = Node(
        package="lasr_vision_eye_tracker",
        executable="eye_tracker_action_server",
        name="eye_tracker_action_server",
        output="screen",
    )

    microphone = Node(
        package="microphone",
        executable="mic",
        name="microphone_node",
        output="screen",
    )

    transcribe_speech = Node(
        package="lasr_speech_recognition_whisper",
        executable="transcribe_microphone_server",
        name="whisper_mic_server",
        output="screen",
    )

    return LaunchDescription(
        [
            sim,
            load_motions,
            yolo_service,
            person_following,
            reid_service,
            vlm,
            eye_tracker,
            microphone,
            transcribe_speech,
            llm_service,
        ]
    )
