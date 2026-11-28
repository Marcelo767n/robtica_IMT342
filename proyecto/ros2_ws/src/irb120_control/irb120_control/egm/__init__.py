"""Modo EGM (seguimiento en tiempo real a 4 ms). Contrato: docs/EGM_SEGUIMIENTO.md.

  config.py     parámetros (config/egm.yaml)
  limitador.py  generador de consigna por ciclo: velocidad, aceleración, límites, altura del TCP, salto
  objetivo.py   pose/ángulos pedidos → objetivo articular fresco (IK de Pieper, rama más cercana)
  servidor.py   un paso por paquete EgmRobot → EgmSensor, estadísticas y motivos de retención
  nodo_egm.py   nodo ROS 2 irb120_egm
  sim_irc5.py   IRC5 simulado por UDP en localhost (irb120_egm_sim)
  rws_egm.py    instalar LabEgm, pcEgmPedir y arranque de ServidorEgm por RWS
  configurar.py dispositivo UDPUC del IRC5 por RWS (leer, cargar, reinicio con confirmación)
  orden.py      publica una orden en /irb120/egm/orden
"""
