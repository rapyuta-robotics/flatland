# The upstream launch files set world_path but none of the parameters of the
# world plugins file. The server must start with them and offer its services.
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from flatland_msgs.srv import SpawnModel
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


@pytest.mark.launch_test
def generate_test_description():
    launch_file = PathJoinSubstitution(
        [FindPackageShare('flatland_server'), 'launch', LaunchConfiguration('launch_file')])
    return launch.LaunchDescription([
        DeclareLaunchArgument('launch_file'),
        IncludeLaunchDescription(AnyLaunchDescriptionSource(launch_file)),
        launch_testing.actions.ReadyToTest(),
    ])


class TestServerStarts(unittest.TestCase):

    def test_spawn_model_service_is_offered(self, proc_info):
        rclpy.init()
        try:
            node = rclpy.create_node('server_launch_test')
            client = node.create_client(SpawnModel, 'spawn_model')
            self.assertTrue(client.wait_for_service(timeout_sec=30.0))
            node.destroy_node()
        finally:
            rclpy.shutdown()


@launch_testing.post_shutdown_test()
class TestServerExit(unittest.TestCase):

    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
