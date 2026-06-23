
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

def generate_launch_description():
    rosbag_path = "/media/ubuntu/T7Shield/edgar_rosbag/dev-kit/merged_bag"

    tracking_node = Node(
        package= "tracking_3d",
        executable="tracking_3d",
        name="tracking_3d",
        output="screen",
        parameters=[{"use_sim_time":True}]
    )

    launcher = LaunchDescription([tracking_node])
    previous_process = None

    process = ExecuteProcess(
        cmd=["ros2", "bag", "play","-s","mcap", rosbag_path, "--clock","--read-ahead-queue-size", "10000"],
        output="screen"
    )
    launcher.add_action(process)


    return launcher