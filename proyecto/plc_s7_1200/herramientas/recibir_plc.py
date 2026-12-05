#!/usr/bin/env python3
"""Arranca el diagnóstico TCP de la celda desde la carpeta del PLC."""
import sys
from pathlib import Path


def main():
    proyecto = Path(__file__).resolve().parents[2]
    paquete = proyecto / 'ros2_ws' / 'src' / 'irb120_control'
    if not paquete.is_dir():
        sys.exit('Falta ros2_ws/src/irb120_control. Ejecuta este archivo dentro del repositorio completo.')

    sys.path.insert(0, str(paquete))
    from irb120_control.celda_profinet.diagnostico import main as diagnostico

    # Los argumentos del operador pueden sobrescribir el destino de escucha de la mesa.
    diagnostico(['--host', '192.168.125.69', '--todas', *sys.argv[1:]])


if __name__ == '__main__':
    main()
