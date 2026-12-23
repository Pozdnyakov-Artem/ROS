"""Полоса -> стейт-машина -> защитный останов -> /cmd_vel; sim:=true поднимает симулятор."""

# disturb:=<профиль> ставит между симулятором и контуром узел помех (robocar_sim_tools)

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# пределы адаптера и разгон привода симулятора вместо пределов runtime r6
# (0.1 м/с, 0.3 рад/с, 0.25 м/с^2, 0.75 рад/с^2)
SIM_LIMITS = {'max_linear': 0.40, 'max_angular': 1.25, 'accel_linear': 0.5, 'accel_angular': 2.5}
# скорости симулятора, но разгон как в r6: проверка станций на инерционном приводе
SIM_SPEED_R6_ACCEL = {'max_linear': 0.40, 'max_angular': 1.25}
# пределы, поднятые на роботе (tools/robot/runtime_limits.patch), разгон прежний
ROBOT_LIMITS = {'max_linear': 0.35, 'max_angular': 0.7}
# с пределами r6 стройка должна знать, что привод поворачивает не быстрее 0.3 рад/с: тогда
# она сама едет медленнее там, где змейка требует большего (иначе runtime обрежет команду,
# и робот не успеет отвернуть от блока)
# файлом, а не словарём: словарь ROS применяет к узлу после всех файлов, и calib его не
# перекрывал (23.12 на роботе стройка ехала с 0.3 рад/с вместо 0.6 из race.yaml)
R6_STATIONS = 'r6_stations.yaml'
# топики датчиков, которые узел помех повторяет в /disturbed/...
SENSORS = ('/camera/image_raw', '/scan', '/odom', '/imu')


def stack(context):
    config = LaunchConfiguration('config')
    platform = LaunchConfiguration('platform').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    if use_sim_time == 'auto':
        # runtime на роботе работает по системным часам
        use_sim_time = 'false' if platform == 'robot' else 'true'
    # калибровка цветов с трассы (tools/calib/fit.py) поверх config
    calib = LaunchConfiguration('calib').perform(context)
    over = [os.path.expanduser(p) for p in calib.split(',') if p] \
        + [{'use_sim_time': use_sim_time == 'true'}]
    params = [config] + over
    limits = LaunchConfiguration('runtime_limits').perform(context)
    # пределы скорости r6 действуют на роботе и в имитации runtime_limits:=r6
    slow_drive = platform == 'robot' or (platform == 'fake' and limits == 'r6')
    # файл calib может поднять предел стройки вместе с пределами runtime
    r6 = os.path.join(get_package_share_directory('robocar_bringup'), 'config', R6_STATIONS)
    mission_params = [config, r6] + over if slow_drive else params
    disturb = LaunchConfiguration('disturb').perform(context)
    nodes = []
    sensors = []
    camera = '/camera/image_raw'
    if disturb != 'off':
        # имя профиля из robocar_sim_tools/profiles или путь к своему yaml
        profile = disturb if os.sep in disturb else os.path.join(
            get_package_share_directory('robocar_sim_tools'), 'profiles', disturb + '.yaml')
        if not os.path.isfile(profile):
            raise RuntimeError(f'нет профиля помех {profile}')
        nodes.append(Node(package='robocar_sim_tools', executable='disturb', output='screen',
                          parameters=[profile, {'use_sim_time': use_sim_time == 'true'}]))
        sensors = [(topic, '/disturbed' + topic) for topic in SENSORS]
        camera = '/disturbed' + camera
    if platform == 'robot':
        # на роботе гироскоп публикует Pixhawk (10 Гц), отдельного /imu нет
        sensors = [('/imu', '/ap/imu/experimental/data')]
        if LaunchConfiguration('camera').perform(context) == 'true':
            nodes.append(Node(package='robocar_platform', executable='camera', output='screen',
                              parameters=params + [{'fps': float(
                                  LaunchConfiguration('camera_fps').perform(context))}]))
    # sim: защита пишет прямо в /cmd_vel; fake и robot: в прослойку runtime
    safety_out = [] if platform == 'sim' else [('cmd_vel', 'cmd_vel_safe')]
    nodes += [
        Node(package='lane_controller', executable='lane_controller', output='screen',
             parameters=params,
             remappings=[('color/image', camera), ('cmd_vel', 'lane/cmd_vel')]),
        Node(package='robocar_mission', executable='mission', output='screen',
             parameters=mission_params, remappings=sensors),
        Node(package='robocar_safety', executable='safety_gate', output='screen',
             parameters=params, remappings=safety_out + sensors),
    ]
    if platform == 'robot':
        nodes.append(Node(package='robocar_platform', executable='platform', output='screen',
                          parameters=params))
    elif platform == 'fake':
        # /cmd_vel слушает адаптер симулятора, поэтому команды идут в имитацию runtime
        # по отдельному топику, а она пишет в /sim/cmd_vel
        to_fake = [('cmd_vel', 'fake/cmd_vel')]
        extra = {'sim': [SIM_LIMITS], 'r6accel': [SIM_SPEED_R6_ACCEL],
                 'robot': [ROBOT_LIMITS]}.get(limits, [])
        fake_params = params + extra
        nodes += [
            Node(package='robocar_platform', executable='platform', output='screen',
                 parameters=params, remappings=to_fake),
            Node(package='robocar_platform', executable='fake_runtime', output='screen',
                 parameters=fake_params, remappings=to_fake + sensors),
        ]
    return nodes


def generate_launch_description():
    config = os.path.join(get_package_share_directory('robocar_bringup'), 'config',
                          'robocar.yaml')
    actions = [
        DeclareLaunchArgument('config', default_value=config),
        # файлы поверх config через запятую, поздний важнее (пусто — без них)
        DeclareLaunchArgument('calib', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='auto',
                              choices=['auto', 'true', 'false']),
        DeclareLaunchArgument('sim', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        # sim — напрямую в адаптер симулятора, fake — через прослойку и имитацию runtime r6,
        # robot — через прослойку в настоящий robocar_runtime
        DeclareLaunchArgument('platform', default_value='sim', choices=['sim', 'fake', 'robot']),
        # пределы и разгон имитации runtime: r6 — как на роботе, sim — как у симулятора,
        # r6accel — скорости симулятора с разгоном r6 (0.25 м/с^2, 0.75 рад/с^2),
        # robot — поднятые на роботе 0.25 м/с и 0.7 рад/с с разгоном r6
        DeclareLaunchArgument('runtime_limits', default_value='r6',
                              choices=['r6', 'sim', 'r6accel', 'robot']),
        # помехи симулятора: off — как раньше; pass, real, real_dark, real_bright, real_blind,
        # glare, sensors — профиль узла disturb, контур слушает /disturbed/...
        DeclareLaunchArgument('disturb', default_value='off'),
        # platform:=robot: свой узел камеры (USB, MJPG 640x480) -> /camera/image_raw
        DeclareLaunchArgument('camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('camera_fps', default_value='15'),
    ]
    try:
        sim_launch = os.path.join(get_package_share_directory('robot_bringup'), 'launch',
                                  'autorace_2026.launch.py')
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(sim_launch),
            launch_arguments={'rviz': LaunchConfiguration('rviz')}.items(),
            condition=IfCondition(LaunchConfiguration('sim'))))
    except LookupError:
        pass  # на роботе симулятора нет
    actions.append(OpaqueFunction(function=stack))
    return LaunchDescription(actions)
