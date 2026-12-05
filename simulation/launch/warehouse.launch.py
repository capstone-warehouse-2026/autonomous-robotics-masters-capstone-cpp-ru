"""Запуск склада Webots, часов /clock через Ros2Supervisor и драйвера робота.

Можно вызвать через `ros2 launch` или напрямую через `python3`. Прямой запуск
возвращает ненулевой код, если Webots или драйвер остановились либо появилась
строка ERROR: например, при повреждённом мире, неизвестном PROTO или недостающем
ресурсе. Это важно: после такой ошибки Webots может продолжать неполную сцену.
SIM_GUI=1 открывает окно; иначе используется отрисовка без окна.
SIM_WORLD задаёт файл из simulation/worlds (по умолчанию warehouse.wbt)
или абсолютный путь. SIM_MODE выбирает realtime (по умолчанию) или fast.
"""

import os
import sys

import launch
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import EnvironmentVariable

# Docker Desktop использует ядро WSL хоста, но Webots и контроллеры здесь работают в Linux.
# Стандартная проверка видит только ядро и ошибочно выбирает пути Windows
# (wslpath/webots.exe) и удалённые контроллеры TCP. Исправляем определение только
# внутри контейнера, до того как модули запуска сохранят ссылку на эту функцию.
import webots_ros2_driver.utils as webots_utils


def _configure_container_platform(utils):
    if os.path.isfile('/.dockerenv') or os.path.isfile('/run/.containerenv'):
        utils.is_wsl = lambda: False


_configure_container_platform(webots_utils)

from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher

WORLDS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'worlds')

_state = {'exit_code': None, 'error': None}


def _fail(reason):
    if _state['error'] is None:
        _state['error'] = reason
    return [launch.actions.Shutdown(reason=reason)]


def _on_webots_exit(event, _context):
    _state['exit_code'] = event.returncode
    return [launch.actions.Shutdown(reason=f'Webots exited with code {event.returncode}')]


def _on_driver_exit(event, _context):
    if _state['exit_code'] is not None:
        return None  # Webots уже остановлен; драйвер завершается вслед за ним
    return _fail(f'robot driver exited with code {event.returncode}')


def _on_webots_output(event):
    if _state['error'] is not None:
        return None
    for line in event.text.decode(errors='replace').splitlines():
        if line.lstrip().startswith('ERROR:'):
            return _fail(line.strip())
    return None


def generate_launch_description():
    world = os.environ.get('SIM_WORLD', 'warehouse.wbt')
    webots = WebotsLauncher(
        world=os.path.join(WORLDS_DIR, world),
        gui=EnvironmentVariable('SIM_GUI', default_value='0'),
        mode=os.environ.get('SIM_MODE', 'realtime'),
        ros2_supervisor=True,
    )
    robot_driver = WebotsController(
        robot_name='tiago_base',
        parameters=[
            {'robot_description': os.path.join(
                get_package_share_directory('capstone_sim'), 'resource', 'tiago_base.urdf')},
            {'use_sim_time': True},
        ],
        respawn=False,
    )
    actions = []
    # Scenario supervisors: S2 moves a crossing box, S3 closes a passage.
    for flag, robot, label in (('S2_CROSSING', 's2_crossing', 'S2'),
                               ('S3_BLOCKAGE', 's3_blockage', 'S3')):
        if os.environ.get(flag) != '1':
            continue
        controller = launch.actions.ExecuteProcess(
            cmd=[os.path.join(os.environ['WEBOTS_HOME'], 'webots-controller'),
                 f'--robot-name={robot}',
                 f'/opt/capstone/simulation/controllers/{robot}/{robot}.py'],
            output='screen',
            name=f'{robot}_controller',
        )
        actions.extend([
            launch.actions.RegisterEventHandler(
                launch.event_handlers.OnProcessExit(
                    target_action=controller,
                    on_exit=lambda event, context, label=label: None if context.is_shutdown else
                    _fail(f'{label} controller exited with code {event.returncode}'),
                )
            ),
            controller,
        ])
    if os.environ.get('CAPSTONE_OVERLAY') == '1':
        # Per-group status lines over the 3D view. Display only: if it exits, the simulation goes on.
        actions.append(launch.actions.ExecuteProcess(
            cmd=[os.path.join(os.environ['WEBOTS_HOME'], 'webots-controller'),
                 '--robot-name=status_overlay',
                 '/opt/capstone/simulation/controllers/status_overlay/status_overlay.py'],
            output='screen',
            name='status_overlay_controller',
        ))
    return launch.LaunchDescription([
        webots,
        webots._supervisor,
        robot_driver,
        *actions,
        launch.actions.RegisterEventHandler(
            launch.event_handlers.OnProcessIO(
                target_action=webots, on_stdout=_on_webots_output, on_stderr=_on_webots_output)
        ),
        launch.actions.RegisterEventHandler(
            launch.event_handlers.OnProcessExit(target_action=webots, on_exit=_on_webots_exit)
        ),
        launch.actions.RegisterEventHandler(
            launch.event_handlers.OnProcessExit(target_action=robot_driver, on_exit=_on_driver_exit)
        ),
    ])


if __name__ == '__main__':
    service = launch.LaunchService()
    service.include_launch_description(generate_launch_description())
    launch_status = service.run()
    if _state['error'] is not None:
        print(f'FAIL: simulation did not start cleanly: {_state["error"]}', file=sys.stderr)
        sys.exit(1)
    exit_code = _state['exit_code']
    if exit_code is not None and exit_code < 0:
        # При сигнале остановки (Ctrl+C, docker stop) возвращаем код по правилам оболочки.
        sys.exit(128 - exit_code)
    if exit_code == 0 and os.environ.get('SIM_GUI', '0') == '1':
        sys.exit(0)  # Пользователь закрыл окно Webots
    # Симуляция без окна сама не заканчивается: любое другое завершение Webots — ошибка.
    sys.exit(exit_code or launch_status or 1)
