"""Simülasyonu tek komutla başlatır: Gazebo + robot + walker + planlayıcı.

    ros2 launch hexapod_controller sim.launch.py planner:=astar
    planner: astar | dijkstra | dlite | rrtstar | none (planlayıcı elle başlatılacaksa)
    world:   greenhouse | maze (labirent parametreleri planlayıcıya kendiliğinden verilir)
    gui:     true | false (false = Gazebo penceresi açılmaz)

Adımlar sabit beklemeyle değil, bir öncekinin bitmesiyle ilerler; biri hata verirse her şey kapanır.
Ctrl+C ya da Gazebo penceresini kapatmak hepsini kapatır.
"""
import os
import socket
import sys
from urllib.parse import urlparse

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Dünya -> (başlangıç konumu, planlayıcı parametreleri). Seranın değerleri planner_base.py'nin varsayılanlarıdır.
WORLDS = {
    'greenhouse': (['-x', '-0.9', '-y', '0.75', '-z', '0.01', '-Y', '-1.5708'], {}),
    'maze': (['-x', '-3.0', '-y', '-4.0', '-z', '0.01'],
             {'map_size': 20.0, 'resolution': 0.1, 'inflation': 0.5, 'min_scan_range': 0.6, 'clear_radius': 0.3,
              'goal_tolerance': 0.4, 'goal_x': 4.0, 'goal_y': 4.0, 'lookahead': 0.25}),
}
STAND_UP_S = 1


def results_dir():
    """CSV'ler, --symlink-install ile derlendiyse repo'daki hexapod_controller klasörüne yazılır."""
    source = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    return source if os.path.isfile(os.path.join(source, 'planner_base.py')) else os.getcwd()


def gazebo_running():
    uri = urlparse(os.environ.get('GAZEBO_MASTER_URI') or 'http://localhost:11345')
    with socket.socket() as s:
        return s.connect_ex((uri.hostname, uri.port)) == 0


def stand_up_command():
    """Servolar torksuz başladığı için robot çöker; walker'ın duruş pozuna STAND_UP_S saniyede kaldırılır."""
    sys.path.insert(0, os.path.join(get_package_prefix('hexapod_controller'), 'lib', 'hexapod_controller'))
    import gait_core
    names = [f'{j}_joint_{leg}' for leg in gait_core.LEG_NAMES for j in ('coxa', 'femur', 'tibia')]
    pose = [a for leg in range(6)
            for a in gait_core.leg_ik(leg, *gait_core.neutral_foot(leg, gait_core.DEFAULT_PARAMS))[:3]]
    msg = f'{{joint_names: {names}, points: [{{positions: {pose}, time_from_start: {{sec: {STAND_UP_S}}}}}]}}'
    return ['ros2', 'topic', 'pub', '--once', '/hexapod_joint_group_controller/joint_trajectory',
            'trajectory_msgs/msg/JointTrajectory', msg]


def after(action, name, next_actions):
    """action başarıyla bitince next_actions'ı başlatır; hata verirse simülasyonu kapatır."""
    def on_exit(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [LogInfo(msg=f'HATA: {name} başarısız oldu, simülasyon kapatılıyor.'),
                    EmitEvent(event=Shutdown(reason=f'{name} başarısız'))]
        return next_actions
    return RegisterEventHandler(OnProcessExit(target_action=action, on_exit=on_exit))


def start(context):
    planner, world, gui = (LaunchConfiguration(k).perform(context) for k in ('planner', 'world', 'gui'))
    if gazebo_running():
        raise RuntimeError('Eski bir Gazebo hâlâ açık. Kapatmak için: pkill -9 gzserver; pkill -9 gzclient')
    spawn_args, planner_params = WORLDS[world]
    gazebo_launch = os.path.join(get_package_share_directory('gazebo_ros'), 'launch')
    world_file = os.path.join(get_package_share_directory('hexapod_gazebo'), 'worlds', f'{world}.world')
    model = os.path.join(get_package_share_directory('hexapod_description'), 'urdf', 'hexapod_model.xacro')

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_launch, 'gzserver.launch.py')),
        launch_arguments={'world': world_file, 'server_required': 'true'}.items())
    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': ParameterValue(Command(['xacro ', model]), value_type=str)}])
    spawn = Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
                 arguments=['-topic', 'robot_description', '-entity', 'Golem', *spawn_args])
    broadcaster = Node(package='controller_manager', executable='spawner', output='screen',
                       arguments=['joint_state_broadcaster'])
    controller = Node(package='controller_manager', executable='spawner', output='screen',
                      arguments=['hexapod_joint_group_controller'])
    stand_up = ExecuteProcess(cmd=stand_up_command())
    walk = [Node(package='hexapod_controller', executable='walker.py', output='screen')]
    if planner != 'none':
        walk.append(Node(package='hexapod_controller', executable=f'{planner}_planner.py', output='screen',
                         cwd=results_dir(), parameters=[planner_params] if planner_params else None))

    window = []
    if gui == 'true':
        if os.path.exists('/proc/driver/nvidia/version'):     # Gazebo penceresi ekran kartında çizilsin
            window += [SetEnvironmentVariable('__NV_PRIME_RENDER_OFFLOAD', '1'),
                       SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'nvidia')]
        window += [SetEnvironmentVariable('QT_X11_NO_MITSHM', '1'),
                   IncludeLaunchDescription(
                       PythonLaunchDescriptionSource(os.path.join(gazebo_launch, 'gzclient.launch.py')),
                       launch_arguments={'gui_required': 'true'}.items())]

    return [
        gzserver, state_publisher, spawn,
        after(spawn, 'Robotu yerleştirme', [broadcaster, *window]),
        after(broadcaster, 'joint_state_broadcaster', [controller]),
        after(controller, 'hexapod_joint_group_controller', [stand_up]),
        # Kalkış hareketi bitsin; walker hemen başlarsa eklemlere ani komut gider
        after(stand_up, 'Ayağa kalkma komutu', [TimerAction(period=STAND_UP_S + 1.0, actions=walk)]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('planner', default_value='astar',
                              choices=['astar', 'dijkstra', 'dlite', 'rrtstar', 'none']),
        DeclareLaunchArgument('world', default_value='greenhouse', choices=list(WORLDS)),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=start),
    ])
