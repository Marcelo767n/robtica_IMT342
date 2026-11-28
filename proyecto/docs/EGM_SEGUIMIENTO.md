# Modo EGM: seguimiento en tiempo real (4 ms) con visión

Contrato del modo **EGM** (Externally Guided Motion, opción 689-1 del IRC5). Se **añade** al proyecto sin cambiar lo
que funciona: el modo RWS (`brazo sesion`, módulo `LabJointRws`, panel «Mover»/«Trayectorias», celda) sigue igual.

## 1. Por qué EGM

| | RWS (lo actual) | EGM (nuevo) |
|---|---|---|
| Canal | HTTP, órdenes punto a punto | UDP + Protobuf, ciclo cerrado |
| Periodo | ~100–300 ms por orden | **4 ms** (250 Hz) |
| Uso | posturas, trayectorias planificadas | **seguir un objetivo que se mueve** (visión) |

RWS se sigue usando en el modo EGM para lo que hace bien: leer estado, instalar módulos, mover el puntero de
programa y arrancar/detener RAPID.

## 2. Arquitectura

```
 cámara ─► irb120_vision_seguimiento ──/irb120/egm/objetivo_pose (PoseStamped, base_link)──┐
           (o fuente simulada)                                                             ▼
 RViz pestaña «EGM» ──/irb120/egm/orden──► irb120_egm ◄──UDP 4 ms (EgmRobot / EgmSensor)──► IRC5: LabEgm.mod
                                           IK Pieper + limitador          puerto 6510        EGMRunJoint
                                              │                                                ▲
                                              └─/irb120/panel/orden (egm_iniciar/egm_detener)─► irb120_panel_rws ─RWS─┘
```

- `irb120_egm`: servidor UDP. En cada paquete del robot (4 ms) responde con la siguiente consigna articular.
  Hace la IK (Pieper del Hito 2, rama más cercana a la postura medida), limita velocidad/aceleración por ciclo,
  aplica límites articulares con margen y la caja de trabajo del TCP, y **retiene** (manda la postura medida)
  si el objetivo tiene más de 0,3 s, si la IK falla o si un salto es excesivo.
- `irb120_vision_seguimiento`: fuente del objetivo. `simulado` (figura en el aire, sin cámara), `marcador`
  (cámara + ArUco, OpenCV opcional) y `manual` (marcador interactivo/clic). Publica la pose del TCP deseada.
- `irb120_panel_rws`: el mismo nodo de siempre; se le añaden solo las órdenes `egm_iniciar` / `egm_detener`
  (escriben `pcEgmPedir` y ponen el puntero en `ServidorEgm`), reutilizando su sesión RWS y su mastership.
- Módulo RAPID `LabEgm.mod` (≤ 4900 caracteres), instalado junto a `LabJointRws` (no lo reemplaza).

## 3. Tópicos

| Tópico | Tipo | Publica | Contenido |
|---|---|---|---|
| `/irb120/egm/objetivo_pose` | `geometry_msgs/PoseStamped` | visión | TCP deseado, `frame_id = base_link`, metros |
| `/irb120/egm/objetivo_q` | `sensor_msgs/JointState` | cualquiera | objetivo articular directo (rad), alternativa a la pose |
| `/irb120/egm/orden` | `std_msgs/String` JSON | RViz | `{"accion": "activar"\|"desactivar"\|"retener"\|"soltar"\|"velocidad"\|"fuente", "valor": …}` |
| `/irb120/egm/estado` | `std_msgs/String` JSON, 10 Hz | `irb120_egm` | `{"activo", "enlace", "hz", "latencia_ms", "paquetes", "perdidos", "retenido", "motivo_retencion", "error_seguimiento_deg", "velocidad_pct", "fuente", "objetivo_edad_s", "q_medido", "q_consigna", "rapid"}` |
| `/irb120/egm/medido/joint_states` | `sensor_msgs/JointState` | `irb120_egm` | postura medida por EGM a 50 Hz (rad) |
| `/irb120/vision/estado` | `std_msgs/String` JSON | visión | `{"fuente", "detectado", "hz", "pose", "mensaje"}` |
| `/irb120/vision/imagen` | `sensor_msgs/Image` | visión | imagen anotada (opcional, para RViz) |

## 4. Seguridad (no negociable)

- El PC no sustituye al habilitador, Stop ni paro de emergencia.
- Velocidad por defecto 10 % (tope configurable), aceleración limitada, consigna siempre dentro de límites
  articulares con margen ≥ 10° (regla del proyecto) y TCP ≥ 479 mm sobre la base salvo que la config lo cambie.
- Sin objetivo fresco (> 0,3 s), con IK fallida o salto > umbral: **retener** la postura medida.
- En RAPID: `MaxSpeedDeviation` bajo y `EGM_STOP_HOLD`; si el PC deja de enviar, el IRC5 corta EGM
  (`ERR_UDPUC_COMM`) y el módulo vuelve a esperar.
- Nunca conectarse al robot sin que el usuario lo pida. Probar primero `brazo egm --simulado`.

## 5. Configuración del IRC5 (PENDIENTE, equipo en el laboratorio)

- Opción 689-1 Externally Guided Motion (el respaldo del 17/11 tiene `EGM_ROS.mod` con el dispositivo `ROB_1`,
  señal de que existe; confirmarlo en el FlexPendant).
- Dispositivo UDPUC en Configuración → Communication → Transmission Protocol: nombre (por defecto `ROB_1`),
  dirección remota = IP del PC en la red del robot, puerto 6510. Fragmento: `rapid/egm/SIOC_egm.cfg`.

## 6. Comando único

```bash
brazo egm --simulado   # todo sin robot: IRC5 EGM simulado a 4 ms + panel + RViz + visión simulada
brazo egm              # con el robot: sesión RWS + LabEgm + nodo EGM + visión + RViz
```
