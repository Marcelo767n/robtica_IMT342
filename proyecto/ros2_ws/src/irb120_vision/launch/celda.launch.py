"""ros2 launch de la celda: los mismos nodos que `./brazo.sh celda-ros`. simulado:=true no toca nada real.
Con el robot real el nodo `celda_robot` pide la contraseña RWS en esta terminal."""
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration


def nodos(contexto):
    v = {k: LaunchConfiguration(k).perform(contexto) for k in ('perfil', 'plc', 'simulado', 'una_vez')}
    sim, plc = ['--simulado'] if v['simulado'] == 'true' else [], v['plc'] == 'true'
    def nodo(nombre, *args):
        return ExecuteProcess(cmd=[sys.executable, '-u', '-m', f'irb120_vision.celda_ros.nodo_{nombre}', *args], output='screen')
    per = ['--perfil', v['perfil']]
    ciclo = nodo('ciclo', *per, *(['--plc'] if plc else []), *(['--una-vez'] if v['una_vez'] == 'true' else []))
    return [nodo('robot', *per, *sim), nodo('vision', *per, *sim), *([nodo('plc', *sim)] if plc else []), ciclo,
            RegisterEventHandler(OnProcessExit(target_action=ciclo, on_exit=[EmitEvent(event=Shutdown(reason='terminó el ciclo'))]))]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('perfil'), DeclareLaunchArgument('plc', default_value='true'),
                              DeclareLaunchArgument('simulado', default_value='false'), DeclareLaunchArgument('una_vez', default_value='false'),
                              OpaqueFunction(function=nodos)])
