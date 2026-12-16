"""Celda en nodos ROS 2 (16/12): visión, robot, PLC y ciclo. Arranque: `./brazo.sh celda-ros` (o launch/celda.launch.py).

    nodo_vision ──/celda/vision/estado, /celda/caja, /celda/vision/imagen──▶ nodo_ciclo ──acción /celda/mover──▶ nodo_robot ──▶ IRC5 (RWS)
    nodo_plc ──/plc/entrada──▶ nodo_ciclo ──/plc/salida──▶ nodo_plc ──▶ S7-1200 (TCP 2000)          nodo_robot ──▶ /joint_states (RViz, panel)

La lógica probada en la mesa no cambia: cada nodo envuelve su módulo (vista_cw, mover_cola, puente_plc, ciclo_demo)."""
