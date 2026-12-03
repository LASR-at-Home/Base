import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

from launch.actions import IncludeLaunchDescription, TimerAction, DeclareLaunchArgument
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    sim = DeclareLaunchArgument("sim", default_value="False")

    load_motions = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("skills"),
                "launch",
                "load_motions.launch.py",
            )
        )
    )

    yolo_service = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("lasr_vision_yolo"),
                "launch",
                "service_launch.xml",
            ),
        ),
        launch_arguments={"sim": LaunchConfiguration("sim")}.items(),
    )

    person_following = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("lasr_person_following"),
                "launch",
                "person_following.launch.py",
            )
        )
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

    follow_person = TimerAction(
        period=10.0,
        actions=[
            Node(
                package="skills",
                executable="follow_person",
                name="follow_person",
                output="screen",
            )
        ],
    )

    return LaunchDescription(
        [
            load_motions,
            yolo_service,
            person_following,
            follow_person,
            microphone,
            transcribe_speech,
        ]
    )
