"""Tablero web de la celda (solo lectura): cámara con escaneos, robot y diálogo con el PLC.

  servidor.py       HTTP local (127.0.0.1) + Server-Sent Events; sirve web/ y /camara (MJPEG)
  fuentes_ros.py    hilo rclpy que escucha los tópicos de la celda (no publica nada)
  fuente_vision.py  cliente HTTP de la visión CW (/estado y /flujo); nunca abre la cámara
  diario.py         lógica pura de eventos: enviado, pendiente, confirmado, escaneos, pasos
  cinematica.py     puntos 3D de los eslabones con el DH del Hito 2
  demo.py           datos sintéticos (--demo), sin ROS ni cámara
"""
