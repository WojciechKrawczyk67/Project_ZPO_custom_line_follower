import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from webots_ros2_driver.urdf_spawner import URDFSpawner
from webots_ros2_driver.utils import get_webots_home
from webots_ros2_driver.wait_for_controller_connection import WaitForControllerConnection
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher


def generate_launch_description():
    os.environ['WEBOTS_TMPDIR'] = '/tmp'
    os.environ['TMPDIR'] = '/tmp'

    pkg_share = get_package_share_directory('robot_description')
    xacro_file = os.path.join(pkg_share, 'urdf', 'robot.urdf.xacro')
    world_file = os.path.join(pkg_share, 'worlds', 'robot_world.wbt')
    controllers_file = os.path.join(pkg_share, 'config', 'controllers.yaml')

    urdf_full = xacro.process_file(
        xacro_file, mappings={'use_webots_hardware': 'true'}
    ).toxml()
    urdf_webots = xacro.process_file(
        xacro_file,
        mappings={'use_webots_hardware': 'true', 'include_base_footprint': 'false'},
    ).toxml()

    webots_home = get_webots_home()
    os.environ['WEBOTS_HOME'] = webots_home

    webots = WebotsLauncher(
        world=world_file,
        ros2_supervisor=True,
        gui=LaunchConfiguration('gui', default='true'),
    )
    supervisor = Node(
        package='webots_ros2_driver',
        executable='ros2_supervisor.py',
        namespace='Ros2Supervisor',
        remappings=[('/Ros2Supervisor/clock', '/clock')],
        additional_env={
            'WEBOTS_CONTROLLER_URL': 'ipc://1234/Ros2Supervisor',
            'WEBOTS_HOME': webots_home,
            'PYTHONPATH': f"{webots_home}/lib/controller/python:{os.environ.get('PYTHONPATH', '')}",
        },
        respawn=True,
    )

    spawn_robot = URDFSpawner(
        name='robot',
        robot_description=urdf_webots,
        translation='0 0 0.205',
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': urdf_full}],
    )

    webots_driver = WebotsController(
        robot_name='robot',
        parameters=[{
            'robot_description': xacro_file,
            'xacro_mappings': ['use_webots_hardware:=true'],
            'update_rate': 50,
        }],
        respawn=True,
    )

    controllers_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            'ackermann_controller',
            '--param-file', controllers_file,
            '--controller-manager-timeout', '100',
        ],
    )

    line_follower_node = Node(
        package='robot_brain',
        executable='line_follower_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('line_follower', default='true')),
    )

    return LaunchDescription([
        webots,
        supervisor,
        spawn_robot,
        robot_state_publisher,
        webots_driver,
        WaitForControllerConnection(
            target_driver=webots_driver,
            nodes_to_start=[controllers_spawner],
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=controllers_spawner,
                on_exit=[line_follower_node],
            )
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=webots,
                on_exit=[EmitEvent(event=Shutdown())],
            )
        ),
    ])
