#!/usr/bin/env bash
# brazo.sh · todos los comandos para mover el ABB IRB 120 desde la PC (RWS + LabJointRws v5).
# Uso: ./brazo.sh <comando> [opciones]     ·     ./brazo.sh ayuda
# Cada comando que habla con el robot pide la contraseña RWS de "Default User"; no se guarda.
set -eo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
host="${ROBOT_HOST:-192.168.125.1}"
cmd="${1:-ayuda}"
[[ $# -gt 0 ]] && shift
run() { exec "$here/iniciar.sh" "$@"; }
herramienta_ros() {
  local py="${ROS_PY312:-$HOME/ros_py312/bin/python}"
  [[ -x "$py" ]] || py=$(command -v python3)
  # Las utilidades del sistema pueden depender de módulos de Debian puros. Se agregan
  # solo al proceso de la CLI para no propagar extensiones de otro Python a sus hijos.
  exec "$py" -c 'import runpy, sys
sys.argv = sys.argv[1:]
sys.path.append("/usr/lib/python3/dist-packages")
runpy.run_path(sys.argv[0], run_name="__main__")' "$@"
}

ayuda() {
  cat <<EOF
brazo.sh · IRB 120 desde la PC        (robot: $host · cambiar con ROBOT_HOST=...)

  PREPARAR
    ./brazo.sh enlace          cable, IP de la PC, ping y puerto RWS (no pide contraseña)
    ./brazo.sh diagnostico-irc5  SOLO LECTURA: motores, modo, RAPID y eventos del IRC5 (cuentarrevoluciones, batería SMB)
    ./brazo.sh estado          modo, motores, RAPID, módulo y ángulos; dice qué FALTA
    ./brazo.sh eventos         estado + puntero de programa + últimos mensajes del FlexPendant (solo lectura)
    ./brazo.sh respaldar       copia los módulos RAPID del robot a rapid/respaldo_controlador/ (solo lectura)
    ./brazo.sh limpiar         vacía un objetivo pendiente     (llave AUTO, motores OFF)
    ./brazo.sh instalar        instala LabJointRws v5 (manual) (llave AUTO, motores OFF)
    ./brazo.sh instalar-auto   v5 que acepta modo AUTO         (llave AUTO, motores OFF, con autorización)
    ./brazo.sh cargar-robot    carga la v4 si LabJointRws YA NO ESTÁ en el robot (llave AUTO, motores OFF)
    ./brazo.sh instalar-v6     v4 + rutas SIN paradas (celda-ros la usa sola); volver: instalar-auto --modulo v4

  TODO EN UNO (jueves)
    ./brazo.sh sistema         CELDA CON VISIÓN COMPLETA, SIMULADA: ventana de calibración ArUco, RViz + panel,
                               nodos + PLC simulado y visión CW con cámara simulada (cajas en otras posiciones:
                               --cajas "x,y,yaw,negro|blanco" ...; con la PS Eye: --camara-real)
    ./brazo.sh sistema --real  lo mismo en la mesa real (IRC5 con servidor v4, PLC, PS Eye); pide la contraseña RWS
    ./brazo.sh vision-transformadas --perfil P   matrices homogéneas cámara→base→caja→TCP, IK y verificación FK
    ./brazo.sh vision-evaluar-cw --perfil P --rafagas DIR   evalúa offline el detector CW + voto sobre ráfagas
    ./brazo.sh listo                             ANTES DE PRESENTAR: espera cable y cámara, pone la IP y abre el panel
    ./brazo.sh celda-ros --plc                   CELDA EN NODOS ROS 2 (visión, robot, PLC, ciclo) con el equipo real
                                                 (--lento | --rapido · --baile: baila con la caja de camino al recipiente)
    ./brazo.sh solo-robot                        la celda SIN PLC: cámara y robot (--rapido | --lento | --ensayo)
    ./brazo.sh celda-ros --ensayo --plc          la misma celda ROS 2 toda simulada (--launch: con ros2 launch)
    ./brazo.sh compilar-celda                    compila la acción /celda/mover (una vez)
    ./brazo.sh presentacion [--velocidad N]      PRESENTACIÓN AUTOMÁTICA: cámara, vista CW, fondo y ciclo sin «si» (escribir AUTO)
    ./brazo.sh presentacion --ensayo             el mismo ciclo simulado, sin robot ni cámara
    ./brazo.sh vision-inicio --perfil P          ARRANQUE: revisa red, cámara y ArUco y hace lo que toque (preparar o recalibrar)
    ./brazo.sh vision-preparar --perfil P        CADA VEZ: ubica la cámara con los ArUco (sin robot) y abre la visión
    ./brazo.sh vision-refinar-aruco --perfil P [--escribir]   corrige los ArUco y la lente con las fotos ya guardadas (sin cámara ni robot)
    ./brazo.sh vision-recalibrar --perfil P      recalibra la cámara con el robot en UN comando (cola abierta, CW vacía)
    ./brazo.sh vision-guardar-postura dejar --perfil P   guarda la postura actual (leída por la cola) como dejar
                               (carpetas <fecha>_<etiqueta>/cuadro_*.png): clase por cuadro, decisión, cambios
    ./brazo.sh sesion          una contraseña: comprueba el enlace, guía AUTO (llave, módulo, Motors On,
                               arranque, «Iniciar») y abre RViz + panel + Estudio de trayectorias
    ./brazo.sh sesion --simulado  la misma sesión SIN robot (prueba): RViz + panel + Estudio, robot ficticio
    ./brazo.sh sesion --v4     lo mismo con el módulo de RESPALDO v4 (ya probado: solo articular, órdenes de ≤40°,
                               sin MoveL). Si la v5 no carga o no arranca en el robot, usar este.
                               También vale: ./brazo.sh panel --modulo v4
    ./brazo.sh estudio         solo el Estudio (CustomTkinter): trayectorias A→B→C→A, reglas, gráficas,
                               matemática en LaTeX. --demo sin panel · --puerto 8771 con el simulado
    ./brazo.sh analisis        la ventana de análisis anterior (tkinter, solo lectura)
    ./brazo.sh punto X Y Z R P Y  añade un punto al buzón del panel por el tópico de visión (mm, °, TCP;
                               --simulado para el panel simulado)

  CELDA CON PLC S7-1200 (diseño anterior por TCP; nodos ROS 2 independientes; ver docs/PLC_S7_1200.md)
    ./brazo.sh plc             nodo irb120_plc_s7 (telegrama TCP, puerto 2000) + nodo irb120_celda (traductor)
                               junto al panel ya abierto (sesion/panel). --simulado con ./brazo.sh simulado
    ./brazo.sh nodos           grafo ROS 2 en vivo: nodos, tópicos, quién publica/escucha (--simulado, --png F)
    ./brazo.sh demo            TODO sin robot: RViz + panel simulado + Estudio (--plc: + celda PLC)
    ./brazo.sh tablero         centro de control web (cámara, gemelo 3D, PLC; lanza servicios y calibra la cámara; NO mueve el robot): http://127.0.0.1:8095
                               [--simulado|--real] [--demo] [--puerto N] [--vision URL] [--sesion DIR] [--sin-ros]
    ./brazo.sh plc-simulador   PLC simulado en esta PC (sin hardware): habilitar on · ejecutar 1 40 · pausar…

  CELDA DE CLASIFICACIÓN (PLC ⇄ TCP ⇄ PC ⇄ RWS ⇄ IRC5; contrato: docs/CELDA_PROFINET.md)
    ./brazo.sh celda           nodos del lado robot: irb120_profinet_io (TCP con el PLC, puerto 2000) +
                               irb120_celda_robot + irb120_color. Con `brazo sesion` ya abierta (otra terminal).
                               --config F.yaml · --color manual|simulado|camara · --habilitar · --puerto N
                               --vision-perfil F.yaml activa la lectura Lab con cámara V4L2
    ./brazo.sh celda --simulado  demo SIN robot ni PLC por TCP en localhost: panel simulado + RViz + io + celda
                               + color simulado + PLC simulado (dominio 121). --sin-rviz · --ciclico ·
                               --emergencia-caja N (inyecta una emergencia en la caja N)
                               --vision-perfil F.yaml activa la reproducción de imágenes por caja
                               --dominio-simulado N, --panel-port N y --puerto N permiten aislar el ensayo
                               --color camara SIN --vision-perfil: lee las lecturas de «brazo vision cw» (tópico
                               /irb120/vision/lectura); la cámara tiene un solo dueño, el proceso «brazo vision cw»
    ./brazo.sh celda-orden X   habilitar | deshabilitar | acusar | confirmar_retiro | fuente <f> |
                               color <negro|blanco|no_seguro> (lo mismo que los botones de RViz; --simulado = dominio 121).
                               «confirmar_retiro» autoriza UN retiro de caja negra (también en la página de
                               «brazo vision cw»: botón «Confirmar retiro»). Con robot real siempre se pide.
    ./brazo.sh celda-prueba [--rapida]  prueba SIN ROS ni robot del lazo visión → color → PLC → retiro con cuadros
                               reales del dataset del 9/12 y un PLC simulado; informe en salidas/celda_prueba/
    ./brazo.sh pinza senales   SOLO LECTURA: lista las DO del IRC5 para encontrar la de la pinza (SMC MHZ2-20S)
    ./brazo.sh pinza abrir|cerrar|estado --senal NOMBRE   (abrir/cerrar escriben la DO solo tras teclear SI)
    ./brazo.sh celda-io        diagnóstico del enlace con el PLC: escucha el puerto, imprime lo que manda y
                               responde con todo a 0 (RB_Listo = 0). Nunca mueve el robot. --puerto N

  ANTES DE IR AL LABORATORIO
    ./brazo.sh prelab          chequeo sin robot (≈ 5 min): entorno ROS, panel, pruebas, EGM simulado → BIEN/FALLA
                               Protocolo del día: docs/PROTOCOLO_LABORATORIO_EGM.md

  MODO EGM (4 ms por UDP; RWS sigue igual · docs/EGM_SEGUIMIENTO.md)
    ./brazo.sh egm             TODO con el robot (AUTO): sesión RWS + nodo irb120_egm + RViz (pestaña «EGM»).
                               --manual: en manual reducido (Activar → Conceder → habilitador + Start)
                               Al activar EGM, Mover y Trayectorias del panel salen por EGM.
                               La 1.ª vez revisa/instala por RWS el dispositivo UDPUC y LabEgm (--configurar fuerza)
    ./brazo.sh egm --simulado  lo mismo SIN robot: IRC5 EGM simulado a 4 ms en localhost (--sin-rviz: sin ventanas)
    ./brazo.sh egm-configurar  revisa (y si hace falta carga, con respaldo y «SI» antes de reiniciar) el UDPUC
                               y LabEgm por RWS. --solo-leer: solo diagnóstico
    ./brazo.sh egm-verificar   con EGM activo: J6 ±2° 10 s grabando cada paquete → evidencia JSON + PNG en
                               docs/conexion_abb/evidencias/ y «EGM confirmado: N paquetes a X Hz …» (--simulado)
    ./brazo.sh egm-prueba      autoprueba sin robot ni ventanas (≈ 20 s): IRC5 simulado + nodo + verificación

  MOVER (todo en RViz: panel «IRB 120» + control 3D de la pose)
    ./brazo.sh panel           robot real: ángulos, pose con cinemática inversa, Enviar al robot
    ./brazo.sh arrancar        solo AUTO: pone el puntero en ServidorPC y arranca RAPID (luego «Iniciar» en el FlexPendant)
    ./brazo.sh simulado        lo mismo sin robot, para practicar     (añadir --web para la página local)
    ./brazo.sh terminal        prompt de órdenes: j6 +5 · j3= 20 · abs 0 0 0 0 30 0 · estado · fin
    ./brazo.sh mover j6 +5     una sola orden y sale

  CERRAR
    ./brazo.sh terminar        termina ServidorPC en el robot (pcFin=1)

  OTROS
    ./brazo.sh compilar        compila el panel «IRB 120» de RViz (una vez, o tras cambiarlo)
    ./brazo.sh pruebas         pruebas offline (sin robot ni red)
    ./brazo.sh vision          banco de visión (usar --help)
    ./brazo.sh vision escena   mesa y cámara en RViz (dominio simulado por defecto)
    ./brazo.sh vision encuadre --perfil F.yaml
                               ajusta altura, encuadre y luz en vivo (abrir http://127.0.0.1:8090)
    ./brazo.sh vision cw --perfil F.yaml [--video X.avi | --rafaga DIR] [--balance B G R] [--calibracion cinta_base.yaml]
                               detector CW negro/blanco en vivo: recuadro, área de referencia, voto (http://127.0.0.1:8091);
                               con cinta_base.yaml junto al perfil añade pose de la caja en base_link, agarre y bloqueos.
                               --rviz [--dominio 121] [--simulado]: la caja detectada en 3D, la celda y la imagen en RViz
                               (dominio 121 = simulado por defecto; 120 exige calibración medida) y el botón web
                               «Enviar al buzón» (una pose de aproximación al panel; nunca automático, no mueve el robot)
    ./brazo.sh vision demo [--toma mov_negro_02] [--rviz]
                               reproduce una toma del dataset del 9/12 con calibración PROVISIONAL de demostración
                               (simulado, sin cámara ni robot). Ver en RViz: terminal 1 `./brazo.sh sesion --simulado`,
                               terminal 2 `./brazo.sh vision demo --rviz`
    ./brazo.sh vision calibrar-cinta --perfil F.yaml (--puntos puntos_cinta.csv --z-cinta-mm Z --altura-camara-mm H
                               [--camara-xy-mm X Y] [--max-mm 5] | --provisional prov.yaml) [--imagen ref.png]
                               calibración plana píxel→base_link de la cinta (la provisional bloquea el robot real)
    ./brazo.sh vision estadisticas --perfil F.yaml --dataset DIR --salida X.json
                               distribuciones L*/croma/área del conjunto de ajuste y umbrales propuestos
    ./brazo.sh vision evaluar --perfil F.yaml --dataset DIR --conjunto {ajuste,reservado,todo} --salida DIRNUEVO
                               detector móvil sobre tomas grabadas: aciertos, latencias e imágenes anotadas
    ./brazo.sh vision-proponer-retiro --x X --y Y --yaw G [--q-previa J1..J6] [--senal DO7] [--escribir RUTA]
                               propone el retiro de una caja por etapas (aprox, bajar de 5 en 5 mm, cerrar, subir,
                               dejar, fuera_de_zona) como líneas JSONL para `vision-cola`; reutiliza la IK. Por defecto
                               solo imprime (ensayo); --escribir agrega al cola_movimientos.jsonl. No mueve nada
                               --aprox-mm 60 --solo-aprox = verificación en alto; --devolver = deja la caja donde estaba;
                               --desde-ultima = parte de la última postura medida por la cola
                               15/12 pinza «en C»: inclinación 75° (casi horizontal, dedos a los lados, entra desde el robot);
                               si 75° no alcanza se RECHAZA. Con >= 45° exige --varilla-z H (Z MEDIDA de la varilla de la guarda;
                               holgura < 5 mm rechaza) o --sin-varilla (la quitaron); sin ninguna solo se escribe --solo-aprox
    ./brazo.sh vision-ajuste-lateral mover --izquierda MM | --derecha MM [--perfil P] [--escribir COLA]
                               tras la verificación en alto, corre la pinza ≤ 2 mm (acumulado ≤ 8) a lo largo de los dedos,
                               misma orientación y altura. IZQUIERDA/DERECHA = mirando DESDE EL ROBOT HACIA LA CAJA, en la dirección
                               de entrada de la pinza (izquierda = esa dirección girada +90° sobre Z). Parte de la última postura
                               medida; sin --escribir es ensayo; solo en alto (> 40 mm sobre la tapa)
    ./brazo.sh vision-ajuste-lateral guardar | ver | borrar [--inclinacion G]
                               guardar: pasa el pendiente a definitivo (comprueba «llegada» en la cola) en sesion_cw/ajuste_agarre.yaml
                               (desfase y de la herramienta, lo suma vision-proponer-retiro); ver; borrar (pendiente o definitivo)
    ./brazo.sh vision-verificar-cuentas posturas --perfil F.yaml [--desde J1..J6 | --desde-ultima] [--escribir RUTA]
                               comprueba con la cámara que los cuentarrevoluciones están bien: propone 6 posturas ALTAS
                               (copia de la calibración del 12/12, etiquetas cta*) para `vision-cola`; sin --escribir es ensayo
    ./brazo.sh vision-verificar-cuentas capturar --perfil F.yaml [--puntos 6]
                               fotografía cada cta* nuevo de toques_robot.csv (parar antes «Visión CW»: la cámara tiene un
                               solo dueño) y compara la punta vista con la del controlador; informe y veredicto
    ./brazo.sh vision-verificar-cuentas informe --perfil F.yaml [--prefijo cta] [--fotos DIR] [--toques CSV] [--camara YAML]
                               lo mismo desde fotos guardadas, sin cámara. NO reemplaza mirar las 6 marcas ni la
                               verificación en alto: COHERENTE no autoriza a bajar. Salida 0 solo con COHERENTE
    ./brazo.sh vision-ros launch irb120_vision captura.launch.py perfil:=F.yaml
                               inicia captura desde el paquete compilado con el Python de ROS
    ./brazo.sh ayuda           esta ayuda y los pasos del FlexPendant

FLEXPENDANT · MANUAL (motores ON mientras se sostiene el habilitador)
  1. Llave en Manual (reducido). Editor de programas → Depurar → Comprobar programa.
  2. Depurar → PP a rutina → LabJointRws / ServidorPC. NUNCA Start con el puntero en main.
  3. Quickset → Velocidad 25 %.
  4. En la PC: ./brazo.sh panel (o terminal). En el FlexPendant pulsar «Conceder» (acceso remoto).
  5. Habilitador a media posición → Start → «Iniciar» antes de 30 s.

FLEXPENDANT · AUTO (motores ON fijos; solo con autorización y nadie al alcance del brazo)
  1. Llave AUTO, motores OFF: ./brazo.sh instalar-auto
  2. Llave Manual: Comprobar programa y PP a rutina → ServidorPC.
  3. Llave AUTO, confirmar el diálogo y botón Motors On del controlador.
     En AUTO el controlador lleva el puntero a main: en la PC ./brazo.sh arrancar (pone el puntero en
     ServidorPC, lo comprueba y arranca) y en el FlexPendant pulsar «Iniciar».
  4. En la PC: ./brazo.sh panel. Al terminar: llave AUTO, motores OFF, ./brazo.sh instalar.

PARAR EL ROBOT: soltar el habilitador, Stop, Motors Off o paro de emergencia.
Ctrl+C en la PC NO detiene el robot.
EOF
}

case "$cmd" in
  ayuda|help|-h|--help) ayuda ;;
  prelab)
    # Chequeo SIN robot antes de ir al laboratorio (≈ 5 min): entorno ROS, panel compilado, pruebas, EGM simulado.
    set +e
    ok=(); mal=()
    paso() { local nombre="$1"; shift; printf '\n== %s\n' "$nombre"; if "$@"; then ok+=("$nombre"); else mal+=("$nombre"); fi; }
    paso "Python 3.12 y entorno ~/ros_py312" bash -c '/usr/bin/python3.12 --version && "$HOME/ros_py312/bin/python" -c "import requests, numpy, yaml; print(\"venv OK\")"'
    paso "ROS 2 Jazzy (rclpy, protobuf)" bash -c 'source /opt/ros/jazzy/setup.bash && "$HOME/ros_py312/bin/python" -c "import rclpy, google.protobuf; print(\"rclpy y protobuf OK\")"'
    paso "matplotlib (figuras de evidencia)" /usr/bin/python3 -c "import matplotlib; print('matplotlib', matplotlib.__version__)"
    paso "Panel de RViz compilado y al día" bash -c '
      so=$(ls '"$here"'/install/irb120_rviz_panel/lib/*.so 2>/dev/null | head -1)
      [[ -n "$so" ]] || { echo "sin compilar: ./brazo.sh compilar"; exit 1; }
      nuevo=$(find '"$here"'/src/irb120_rviz_panel -newer "$so" -name "*.[ch]pp" | head -3)
      [[ -z "$nuevo" ]] || { echo "fuentes más nuevas que el panel compilado: ./brazo.sh compilar"; echo "$nuevo"; exit 1; }
      echo "panel compilado: $so"'
    paso "Módulos RAPID ≤ 4900 caracteres" bash -c '
      for m in '"$here"'/src/irb120_control/rapid/rws_mover/LabJointRws.mod '"$here"'/src/irb120_control/rapid/rws_mover/LabJointRws_v4.mod '"$here"'/src/irb120_control/rapid/egm/LabEgm.mod; do
        n=$(wc -c < "$m"); printf "  %-22s %5d\n" "$(basename "$m")" "$n"; [[ $n -le 4900 ]] || exit 1; done'
    paso "Firewall no bloquea EGM (UDP 6510)" bash -c '
      if grep -qs "^ENABLED=yes" /etc/ufw/ufw.conf; then
        echo "ufw ACTIVO: los paquetes del IRC5 no llegarían. Abrir solo el puerto EGM para el robot:"
        echo "  sudo ufw allow from 192.168.125.1 to any port 6510 proto udp"; exit 1; fi
      echo "ufw desactivado: el puerto 6510/UDP queda libre"'
    paso "Pruebas offline (brazo pruebas)" "$here/brazo.sh" pruebas
    paso "Autoprueba EGM simulada (250 Hz)" "$here/brazo.sh" egm-prueba
    printf '\n== Red del robot (informativo: en casa es normal que no esté)\n'
    ip -br addr | grep -E '192\.168\.125\.' || echo "   sin interfaz en 192.168.125.x (conectar el cable al X2 Service en el laboratorio)"
    printf '\n================ RESUMEN PRELAB ================\n'
    for x in "${ok[@]}"; do echo "  BIEN   $x"; done
    for x in "${mal[@]}"; do echo "  FALLA  $x"; done
    if [[ ${#mal[@]} -eq 0 ]]; then echo "Todo listo para el laboratorio: seguir docs/PROTOCOLO_LABORATORIO_EGM.md"; exit 0; fi
    echo "Corregir lo que FALLA antes de ir."; exit 1 ;;
  enlace)
    echo "== IP de la PC en la red del robot (192.168.125.x)"
    ip -br addr | grep -E '192\.168\.125\.' || echo "   NINGUNA: conectar el cable al puerto X2 Service y esperar el DHCP."
    echo "== Ping a $host"
    if ping -c 3 -W 1 "$host"; then echo "   OK"; else echo "   SIN RESPUESTA"; exit 2; fi
    echo "== Puerto RWS (HTTP 80)"
    if timeout 3 bash -c ": </dev/tcp/$host/80" 2>/dev/null; then echo "   ABIERTO: siguiente paso ./brazo.sh estado"
    else echo "   CERRADO"; exit 2; fi ;;
  estado)   run rws_mover estado --host "$host" "$@" ;;
  limpiar)  run rws_j6 limpiar --host "$host" "$@" ;;
  respaldar) run respaldar --host "$host" "$@" ;;
  instalar) run rws_mover instalar --host "$host" "$@" ;;
  instalar-auto)
    echo "Instala la variante que deja mover el robot en AUTO, SIN habilitador."
    echo "Solo con autorización del responsable y nadie dentro del alcance del brazo."
    read -r -p 'Escribir AUTO para continuar: ' answer
    [[ "$answer" == AUTO ]] || { echo "Cancelado."; exit 1; }
    run rws_mover instalar --auto --host "$host" "$@" ;;
  cargar-robot)
    # 16/12: LabJointRws ya no está en el robot: cargarlo por la red (llave AUTO, motores APAGADOS, RAPID detenido). No mueve nada.
    export PYTHONPATH="$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_control.cargar_modulo --host "$host" "$@" ;;
  instalar-v6)
    # 16/12: la v4 más rutas sin paradas intermedias (movimiento continuo). Volver atrás: ./brazo.sh instalar-auto --modulo v4
    echo "Instala LabJointRws v6 (movimiento continuo) para AUTO, SIN habilitador. Cierra antes la celda."
    echo "Llave AUTO, motores APAGADOS y RAPID detenido (Stop). Después: Verificar programa en el FlexPendant."
    read -r -p 'Escribir AUTO para continuar: ' answer
    [[ "$answer" == AUTO ]] || { echo "Cancelado."; exit 1; }
    run rws_mover instalar --auto --modulo v6 --host "$host" "$@" ;;
  panel)    run panel --host "$host" "$@" ;;
  sesion)
    # --simulado: la misma sesión (RViz + panel + Estudio) con un robot ficticio, sin cable ni FlexPendant.
    for a in "$@"; do
      if [[ "$a" == --simulado ]]; then
        args=(); for b in "$@"; do [[ "$b" == --simulado || "$b" == --v4 ]] || args+=("$b"); done
        echo "SESIÓN DE PRUEBA SIN ROBOT: robot simulado, mismas ventanas que la sesión real."
        run panel --simulado --analisis "${args[@]}"
      fi
    done
    "$here/brazo.sh" enlace || { echo; echo 'Sin enlace con el robot: revisar cable y adaptador USB (conectarlo directo a la PC).'; exit 2; }
    run panel --auto --analisis --host "$host" "$@" ;;
  estudio)
    export PYTHONPATH="$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec /usr/bin/python3 -m irb120_control.estudio "$@" ;;
  analisis)
    export PYTHONPATH="$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    [[ "${IRB120_CON_XIM:-}" == 1 ]] || export XMODIFIERS=@im=none   # Tk + ibus (XIM) es muy lento; ver estudio/__init__.py
    exec /usr/bin/python3 -m irb120_control.analisis "$@" ;;
  simulado) run panel --simulado "$@" ;;
  punto)
    # Punto para la trayectoria por el tópico de visión: ./brazo.sh punto X Y Z ROLL PITCH YAW [--simulado]
    dominio=120; args=()
    for a in "$@"; do [[ "$a" == --simulado ]] && dominio=121 || args+=("$a"); done
    [[ ${#args[@]} -eq 6 ]] || { echo 'Uso: ./brazo.sh punto X Y Z ROLL PITCH YAW [--simulado]   (mm y grados, TCP en base_link)'; exit 2; }
    source /opt/ros/jazzy/setup.bash
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=$dominio
    export PYTHONPATH="$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_control.vision.publicar_punto -- "${args[@]}" ;;
  plc)
    # Dos procesos independientes: irb120_plc_s7 (transporte) e irb120_celda (traductor). Ctrl+C cierra ambos.
    dominio=120; args=()
    for a in "$@"; do [[ "$a" == --simulado ]] && dominio=121 || args+=("$a"); done
    source /opt/ros/jazzy/setup.bash
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=$dominio
    export PYTHONPATH="$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    py="${ROS_PY312:-$HOME/ros_py312/bin/python}"
    "$py" -m irb120_control.celda.nodo_celda &
    celda=$!
    trap 'kill $celda 2>/dev/null; wait $celda 2>/dev/null' EXIT INT TERM
    "$py" -m irb120_control.plc.nodo_plc "${args[@]}" ;;
  nodos)
    # Grafo ROS 2 en vivo (nodos, tópicos, quién publica y escucha). --simulado para el panel simulado.
    dominio=120; args=()
    for a in "$@"; do [[ "$a" == --simulado ]] && dominio=121 || args+=("$a"); done
    source /opt/ros/jazzy/setup.bash
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=$dominio
    export PYTHONPATH="$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_control.grafo_ros "${args[@]}" ;;
  demo)
    # Todo sin robot: RViz + panel simulado + Estudio. Con --plc, además la celda PLC simulada en segundo plano.
    args=(); conplc=0
    for a in "$@"; do [[ "$a" == --plc ]] && conplc=1 || args+=("$a"); done
    if [[ $conplc == 1 ]]; then
      log="$here/../salidas/demo"; mkdir -p "$log"
      "$here/brazo.sh" plc --simulado > "$log/plc_nodos.log" 2>&1 &
      plc=$!
      trap 'kill $plc 2>/dev/null; wait $plc 2>/dev/null' EXIT INT TERM
      echo "Celda PLC simulada en segundo plano (registro: salidas/demo/plc_nodos.log)."
      echo "En OTRA terminal: ./brazo.sh plc-simulador   (habilitar on · ejecutar 1 30 · pausar · reanudar)"
    fi
    echo "Para ver los nodos conectados: ./brazo.sh nodos --simulado --png salidas/grafo_ros.png"
    "$here/brazo.sh" simulado --analisis "${args[@]}" ;;
  plc-simulador)
    export PYTHONPATH="$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec /usr/bin/python3 -m irb120_control.plc.simulador "$@" ;;
  listo)
    # 16/12: ANTES DE PRESENTAR, un solo comando: espera el cable y la cámara, pone la IP de la PC y abre el panel. No mueve el robot.
    ip_pc=192.168.125.69; cam=/dev/v4l/by-id/usb-OmniVision_Technologies__Inc._USB_Camera-B4.09.24.1-video-index0; dicho=""
    while true; do
      red="$(ls /sys/class/net | grep '^enx' | head -1 || true)"; falta=""
      [[ -n "$red" ]] || falta="el adaptador USB de red"
      [[ -e "$cam" ]] || falta="${falta:+$falta y }la cámara USB"
      [[ -z "$falta" ]] && break
      [[ "$falta" == "$dicho" ]] || echo "FALTA conectar: $falta. Espero aquí (Enter = abrir el panel igual)."
      dicho="$falta"
      if read -r -t 2; then break; fi
    done
    if [[ -n "$red" ]]; then
      for _ in 1 2 3 4 5 6 7 8; do ip -4 -o addr show | grep -q " $ip_pc/" && break; sleep 1; done      # la pone sola «Conexión cableada 1»
      if ip -4 -o addr show | grep -q " $ip_pc/"; then echo "IP $ip_pc: ok"
      else echo "Pongo la IP $ip_pc en $red (pide TU contraseña de Ubuntu):"; sudo ip link set "$red" up; sudo ip addr add "$ip_pc/24" dev "$red" || true; fi
      for x in "192.168.125.1 robot" "192.168.125.30 PLC"; do
        set -- $x; if ping -c 1 -W 2 "$1" >/dev/null 2>&1; then echo "$2 ($1): responde"; else echo "$2 ($1): NO responde (¿encendido, cable?)"; fi
      done
    fi
    [[ -e "$cam" ]] && echo "cámara: conectada" || echo "cámara: NO está"
    echo "Panel: http://127.0.0.1:8095 → Control. NO cierres esta terminal."
    (sleep 5; xdg-open http://127.0.0.1:8095 >/dev/null 2>&1) &
    exec "$here/brazo.sh" tablero --real ;;
  tablero)
    # Centro de control web (solo lectura): cámara con escaneos, robot y diálogo con el PLC. http://127.0.0.1:8095
    modo=simulado; args=()
    while [[ $# -gt 0 ]]; do
      case "$1" in
        --simulado) modo=simulado ;;
        --real) modo=real ;;
        *) args+=("$1") ;;
      esac
      shift
    done
    [[ $modo == real ]] && dominio=120 || dominio=121
    source /opt/ros/jazzy/setup.bash
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=$dominio PYTHONDONTWRITEBYTECODE=1
    export PYTHONPATH="$here/src/irb120_control:$here/src/irb120_conexion:$here/src/irb120_vision${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_control.tablero.servidor "--$modo" "${args[@]}" ;;
  egm|egm-prueba)
    # Modo EGM: nodo irb120_egm (UDP 4 ms) junto a la sesión RWS de siempre. docs/EGM_SEGUIMIENTO.md
    simulado=0; sinrviz=0; configurar=0; manual=0; vision=""; args=()
    [[ "$cmd" == egm-prueba ]] && { simulado=1; sinrviz=1; }
    while [[ $# -gt 0 ]]; do
      case "$1" in
        --simulado) simulado=1 ;;
        --sin-rviz) sinrviz=1 ;;
        --configurar) configurar=1 ;;
        --manual) manual=1 ;;
        --vision) vision="$2"; shift ;;
        *) args+=("$1") ;;
      esac
      shift
    done
    source /opt/ros/jazzy/setup.bash
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
    export PYTHONPATH="$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    py="${ROS_PY312:-$HOME/ros_py312/bin/python}"
    log="$here/../salidas/egm"; mkdir -p "$log"
    pids=()
    cerrar() {   # Ctrl-C ordenado (el nodo EGM desactiva EGM al recibirlo) y después se fuerza; nunca falla
      [[ ${#pids[@]} -gt 0 ]] || return 0
      kill -INT "${pids[@]}" 2>/dev/null || true; sleep 1; kill "${pids[@]}" 2>/dev/null || true; wait 2>/dev/null || true
    }
    trap cerrar EXIT INT TERM
    if [[ $simulado == 1 ]]; then
      export ROS_DOMAIN_ID=121
      echo "EGM SIN ROBOT (dominio 121): IRC5 simulado a 4 ms en localhost. Registros en salidas/egm/*.log"
      "$py" -m irb120_control.egm.sim_irc5 > "$log/sim_irc5.log" 2>&1 & pids+=($!)
      nodo=(--simulado); [[ $sinrviz == 1 ]] && nodo+=(--activar --soltar)
      "$py" -m irb120_control.egm.nodo_egm "${nodo[@]}" > "$log/nodo_egm.log" 2>&1 & pids+=($!)
    else
      export ROS_DOMAIN_ID=120
      "$here/brazo.sh" enlace || { echo; echo 'Sin enlace con el robot: revisar cable y adaptador USB.'; exit 2; }
      marca="$log/configurado_$host.ok"
      if [[ $configurar == 1 || ! -f "$marca" ]]; then
        echo "Revisando por RWS el dispositivo UDPUC y el módulo LabEgm (solo la primera vez; --configurar lo repite)."
        "$here/iniciar.sh" egm_configurar --host "$host" --con-modulo && touch "$marca" \
          || { echo 'Configuración EGM sin terminar: ver el mensaje de arriba (brazo egm-configurar --solo-leer).'; exit 3; }
      fi
      "$py" -m irb120_control.egm.nodo_egm > "$log/nodo_egm.log" 2>&1 & pids+=($!)
    fi
    if [[ -n "$vision" ]]; then
      "$py" -m irb120_control.vision.seguimiento --fuente "$vision" > "$log/vision.log" 2>&1 & pids+=($!)
    fi
    if [[ "$cmd" == egm-prueba ]]; then
      sleep 4
      "$py" -m irb120_control.egm.verificar --duracion 8 --salida "$log/verificacion" "${args[@]}"
      rc=$?; trap - EXIT INT TERM; cerrar
      [[ $rc == 0 ]] && echo "AUTOPRUEBA EGM: BIEN" || echo "AUTOPRUEBA EGM: FALLÓ (código $rc; ver salidas/egm/*.log)"
      exit $rc
    fi
    echo "Pestaña «EGM» de RViz: Activar EGM → Mover y Trayectorias salen por EGM. Comprobar: brazo egm-verificar$([[ $simulado == 1 ]] && echo ' --simulado')"
    if [[ $simulado == 1 ]]; then
      extra=(); [[ $sinrviz == 1 ]] && extra=(--no-rviz --no-browser)
      # en segundo plano + wait: una señal al script cierra todo enseguida (bash no espera al panel)
      "$here/iniciar.sh" panel --simulado "${extra[@]}" "${args[@]}" & pids+=($!)
      wait "${pids[-1]}" || true
    elif [[ $manual == 1 ]]; then
      echo "MANUAL REDUCIDO: Activar EGM en RViz → «Conceder» en el FlexPendant → habilitador + Start."
      "$here/iniciar.sh" panel --analisis --host "$host" "${args[@]}"
    else
      "$here/iniciar.sh" panel --auto --analisis --host "$host" "${args[@]}"
    fi ;;
  egm-configurar)
    set +e
    "$here/iniciar.sh" egm_configurar --host "$host" --con-modulo "$@"; rc=$?
    [[ $rc == 0 && " $* " != *" --solo-leer "* ]] && { mkdir -p "$here/../salidas/egm"; touch "$here/../salidas/egm/configurado_$host.ok"; }
    exit $rc ;;
  egm-verificar)
    dominio=120; args=()
    for a in "$@"; do [[ "$a" == --simulado ]] && dominio=121 || args+=("$a"); done
    source /opt/ros/jazzy/setup.bash
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=$dominio PYTHONDONTWRITEBYTECODE=1
    export PYTHONPATH="$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_control.egm.verificar "${args[@]}" ;;
  celda)
    # Lado robot de la celda PROFINET. Real: dominio 120, requiere el panel (`brazo sesion`) en otra terminal.
    # --simulado: dominio 121 y TODO en esta orden (panel simulado + RViz + nodos + PLC simulado por TCP en localhost).
    dominio=120; dominio_solicitado=""; simulado=0; sinrviz=0; args=(); plcargs=(); cfg=""; color=""; perfil=""; puerto=""; hab=()
    while [[ $# -gt 0 ]]; do
      case "$1" in
        --simulado) simulado=1 ;;
        --dominio-simulado)
          dominio_solicitado="${2:?Falta el número de --dominio-simulado}"
          shift ;;
        --sin-rviz) sinrviz=1 ;;
        --ciclico) plcargs+=(--ciclico) ;;
        --emergencia-caja) plcargs+=(--emergencia-caja "$2"); shift ;;
        --config) cfg="$2"; shift ;;
        --color) color="${2:?Falta la fuente de --color}"; shift ;;
        --vision-perfil) perfil="${2:?Falta el archivo de --vision-perfil}"; shift ;;
        --puerto) puerto="${2:?Falta el número de --puerto}"; shift ;;
        --habilitar) hab=(--habilitar) ;;
        *) args+=("$1") ;;
      esac
      shift
    done
    if [[ -n "$dominio_solicitado" ]]; then
      if [[ $simulado != 1 || ! "$dominio_solicitado" =~ ^[1-9][0-9]{0,2}$ ]] \
        || (( dominio_solicitado > 166 || dominio_solicitado == 120 )); then
        echo "--dominio-simulado requiere --simulado y un entero de 1 a 166 distinto de 120" >&2
        exit 2
      fi
    fi
    if [[ $simulado == 1 ]]; then dominio="${dominio_solicitado:-121}"; fi
    source /opt/ros/jazzy/setup.bash
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=$dominio
    export PYTHONPATH="$here/src/irb120_control:$here/src/irb120_conexion:$here/src/irb120_vision${PYTHONPATH:+:$PYTHONPATH}"
    py="${ROS_PY312:-$HOME/ros_py312/bin/python}"
    directorio_log="salidas/demo"
    [[ -z "$dominio_solicitado" ]] || directorio_log+="/dominio_$dominio"
    log="$here/../$directorio_log"
    mkdir -p "$log"
    cel=(); [[ -n "$cfg" ]] && cel+=(--config "$cfg")
    colarg=(); fuente_celda=(); procesos=()
    trap 'if (( ${#procesos[@]} )); then kill "${procesos[@]}" 2>/dev/null || true; wait "${procesos[@]}" 2>/dev/null || true; fi' EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    if [[ -n "$perfil" ]]; then
      if [[ -n "$color" && "$color" != camara ]]; then
        echo "--vision-perfil requiere la fuente camara" >&2
        exit 2
      fi
      color=camara
      captura=(--perfil "$perfil")
      if [[ $simulado == 1 ]]; then
        captura+=(--solo-reproduccion)
      else
        captura+=(--solo-v4l2)
      fi
      "$py" -m irb120_vision.captura "${captura[@]}" --validar-perfil
      "$py" -m irb120_vision.captura "${captura[@]}" > "$log/celda_vision.log" 2>&1 &
      procesos+=("$!")
      colarg+=(--vision-perfil "$perfil")
      echo "Visión CW activa. Perfil $perfil. Registro en $directorio_log/celda_vision.log"
    fi
    if [[ -n "$color" ]]; then
      colarg+=(--fuente "$color")
      fuente_celda+=(--fuente-color "$color")
    fi
    if [[ $simulado == 1 ]]; then
      [[ -z "$cfg" ]] && cel=(--config "$here/src/irb120_control/config/celda_profinet_demo.yaml")
      puerto="${puerto:-2000}"
      echo "DEMO DE LA CELDA SIN ROBOT NI PLC (dominio $dominio). Registros en $directorio_log/celda_*.log"
      echo "Fuente inicial: ${color:-la indicada en la configuración}."
      "$py" -m irb120_control.celda_profinet.nodo_io "${cel[@]}" --modo tcp --puerto "$puerto" > "$log/celda_io.log" 2>&1 &
      procesos+=("$!")
      "$py" -m irb120_control.celda_profinet.nodo_celda "${cel[@]}" "${hab[@]}" "${fuente_celda[@]}" > "$log/celda_robot.log" 2>&1 &
      procesos+=("$!")
      "$py" -m irb120_control.celda_profinet.color.nodo_color "${cel[@]}" "${colarg[@]}" > "$log/celda_color.log" 2>&1 &
      procesos+=("$!")
      sleep 1
      "$py" -m irb120_control.celda_profinet.plc_simulado --puerto "$puerto" "${plcargs[@]}" > "$log/celda_plc.log" 2>&1 &
      procesos+=("$!")
      extra=(); [[ $sinrviz == 1 ]] && extra=(--no-rviz --no-browser)
      [[ -z "$dominio_solicitado" ]] || extra+=(--dominio-simulado "$dominio")
      "$here/brazo.sh" simulado "${extra[@]}" "${args[@]}"
    else
      [[ -n "${plcargs[*]}" ]] && { echo "--ciclico y --emergencia-caja solo valen con --simulado"; exit 2; }
      echo "Lado robot de la celda (dominio 120). El panel debe estar abierto: ./brazo.sh sesion (otra terminal)."
      "$py" -m irb120_control.celda_profinet.nodo_celda "${cel[@]}" "${hab[@]}" "${fuente_celda[@]}" > "$log/celda_robot.log" 2>&1 &
      procesos+=("$!")
      "$py" -m irb120_control.celda_profinet.color.nodo_color "${cel[@]}" "${colarg[@]}" > "$log/celda_color.log" 2>&1 &
      procesos+=("$!")
      echo "Registros: salidas/demo/celda_robot.log y celda_color.log. Habilitar la celda desde RViz (pestaña «Celda»)."
      [[ -z "$puerto" ]] || args+=(--puerto "$puerto")
      "$py" -m irb120_control.celda_profinet.nodo_io "${cel[@]}" "${args[@]}"
    fi ;;
  celda-orden)
    dominio=120; args=()
    for a in "$@"; do [[ "$a" == --simulado ]] && dominio=121 || args+=("$a"); done
    source /opt/ros/jazzy/setup.bash
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=$dominio
    export PYTHONPATH="$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_control.celda_profinet.orden "${args[@]}" ;;
  celda-prueba)
    export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
    export PYTHONPATH="$here/src/irb120_vision:$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_control.celda_profinet.prueba_vision "$@" ;;
  pinza)
    export PYTHONPATH="$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_control.celda_profinet.pinza_cli "$@" ;;
  celda-io)
    export PYTHONPATH="$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    py="${ROS_PY312:-$HOME/ros_py312/bin/python}"; [[ -x "$py" ]] || py=python3
    exec "$py" -m irb120_control.celda_profinet.diagnostico "$@" ;;
  terminal) run rws_mover interactivo --host "$host" "$@" ;;
  arrancar) run rws_mover arrancar --host "$host" "$@" ;;
  eventos)  run rws_mover eventos --host "$host" "$@" ;;
  diagnostico-irc5)
    export PYTHONPATH="$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_control.diagnostico_irc5 --host "$host" "$@" ;;
  mover)
    [[ $# -gt 0 ]] || { echo 'Uso: ./brazo.sh mover j6 +5   |   mover j3= 20   |   mover abs J1 J2 J3 J4 J5 J6'; exit 2; }
    run rws_mover mover "$@" --host "$host" ;;
  terminar) run rws_mover terminar --host "$host" "$@" ;;
  compilar)
    source /opt/ros/jazzy/setup.bash
    cd "$here"
    # La inspección de setup.py de esta versión de colcon también usa distutils
    # en un subproceso. Limitar esa ruta de módulos al comando de compilación.
    export PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages"
    herramienta_ros "$(command -v colcon)" build --packages-select irb120_rviz_panel irb120_vision "$@" ;;
  vision)
    for argumento in "$@"; do
      if [[ "$argumento" == --buzon-simulado || "$argumento" == --rviz || "${1:-}" == escena ]]; then
        source /opt/ros/jazzy/setup.bash
        export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
        break
      fi
    done
    export PYTHONDONTWRITEBYTECODE=1
    export PYTHONPATH="$here/src/irb120_vision:$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_vision.banco "$@" ;;
  vision-toque)
    export PYTHONDONTWRITEBYTECODE=1
    export PYTHONPATH="$here/src/irb120_vision:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_vision.toque_robot --host "$host" "$@" ;;
  vision-cola)
    export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
    export PYTHONPATH="$here/src/irb120_vision:$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_vision.mover_cola --host "$host" "$@" ;;
  vision-proponer-retiro)
    export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
    export PYTHONPATH="$here/src/irb120_vision:$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_vision.proponer_retiro "$@" ;;
  vision-ajuste-lateral)
    export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
    export PYTHONPATH="$here/src/irb120_vision:$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_vision.ajuste_lateral "$@" ;;
  vision-verificar-cuentas)
    export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
    export PYTHONPATH="$here/src/irb120_vision:$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_vision.verificar_cuentas "$@" ;;
  vision-refinar-aruco)
    export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
    export PYTHONPATH="$here/src/irb120_vision:$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_vision.refinar_aruco "$@" ;;
  vision-aruco-vivo)
    export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
    export PYTHONPATH="$here/src/irb120_vision:$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_vision.aruco_vivo "$@" ;;
  sistema)
    # Sistema completo (calibración ArUco + RViz/panel + celda + visión). Simulado por defecto; --real para la mesa.
    exec bash "$here/sistema.sh" "$@" ;;
  vision-simular-camara)
    export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
    export PYTHONPATH="$here/src/irb120_vision:$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_vision.camara_sim "$@" ;;
  vision-transformadas)
    export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
    export PYTHONPATH="$here/src/irb120_vision:$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_vision.transformadas "$@" ;;
  vision-guardar-postura)
    # 15/12: lee la postura actual con la cola (sin mover) y la guarda en celda_profinet.yaml (dejar | fuera_de_zona)
    export PYTHONDONTWRITEBYTECODE=1
    export PYTHONPATH="$here/src/irb120_vision:$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_vision.guardar_postura "$@" ;;
  solo-robot)
    # 18/12: la celda SIN PLC: la cámara ve la caja y el robot la retira. Mismas opciones (--rapido, --lento, --ensayo, --una-vez).
    sin_plc=(); for a in "$@"; do [[ "$a" == --plc ]] || sin_plc+=("$a"); done
    exec "$here/brazo.sh" celda-ros "${sin_plc[@]}" ;;
  celda-ros)
    # 16/12: la celda en NODOS ROS 2 (visión, robot, PLC y ciclo). Reemplaza a `presentacion`.
    #   ./brazo.sh celda-ros --plc            mesa real, dominio 120 (contraseña RWS una vez)
    #   ./brazo.sh celda-ros --ensayo --plc   todo simulado, dominio 121, en una carpeta temporal
    perfil_c="$here/../salidas/vision/sesion_cw/perfil.yaml"; ensayo=0; lanz=0; args=()
    for a in "$@"; do case "$a" in --ensayo) ensayo=1 ;; --launch) lanz=1 ;; *) args+=("$a") ;; esac; done
    [[ -f "$here/install/irb120_celda_msgs/share/irb120_celda_msgs/local_setup.bash" ]] || { echo "Falta compilar la acción: ./brazo.sh compilar-celda"; exit 1; }
    source /opt/ros/jazzy/setup.bash; source "$here/install/irb120_celda_msgs/share/irb120_celda_msgs/local_setup.bash"
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=120 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
    export PYTHONPATH="$here/src/irb120_vision:$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    py="${ROS_PY312:-$HOME/ros_py312/bin/python}"
    if [[ $ensayo == 1 ]]; then
      export ROS_DOMAIN_ID=121; tmp="$(mktemp -d)"; d="$(dirname "$perfil_c")"
      cp "$perfil_c" "$d/cinta_base.yaml" "$d/camara_robot.yaml" "$d/recuadro_cw.yaml" "$tmp/"
      echo "ENSAYO de la celda ROS 2 sin robot, cámara ni PLC (carpeta $tmp). Ctrl-C para salir."
      if [[ $lanz == 1 ]]; then
        "$py" -c 'import sys; sys.argv=sys.argv[1:]; sys.path.append("/usr/lib/python3/dist-packages"); import runpy; runpy.run_path(sys.argv[0], run_name="__main__")' \
          /opt/ros/jazzy/bin/ros2 launch "$here/src/irb120_vision/launch/celda.launch.py" perfil:="$tmp/perfil.yaml" simulado:=true "${args[@]}"; exit
      fi
      exec "$py" -m irb120_vision.celda_ros.lanzar --perfil "$tmp/perfil.yaml" --simulado "${args[@]}"
    fi
    if [[ " ${args[*]} " != *" --clave-stdin "* ]]; then
      echo " CELDA AUTOMÁTICA (nodos ROS 2): el robot se moverá SOLO. Llave en AUTO, Motors ON, brazo en 0, CW VACÍA y NADIE dentro del alcance."
      echo " Parar el robot: Stop o paro de emergencia (Ctrl-C en la PC NO lo detiene)."
      read -r -p " Escribe AUTO para empezar: " r
      [[ "$r" == AUTO ]] || { echo "Cancelado."; exit 1; }
    fi
    exec "$py" -m irb120_vision.celda_ros.lanzar --perfil "$perfil_c" "${args[@]}" ;;
  compilar-celda)
    # La acción /celda/mover. Los encabezados de Python 3.12 no están en el sistema: se usa PY312_INCLUDE o los que haya en la laptop.
    source /opt/ros/jazzy/setup.bash; cd "$here"; export PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages"
    py="${ROS_PY312:-$HOME/ros_py312/bin/python}"
    inc="${PY312_INCLUDE:-$(for d in /usr/include/python3.12 "$HOME"/.cache/codex-runtimes/*/dependencies/python/include/python3.12; do [[ -f "$d/Python.h" ]] && { echo "$d"; break; }; done)}"
    [[ -n "$inc" ]] || { echo "Faltan los encabezados de Python 3.12 (Python.h): indica su carpeta con PY312_INCLUDE=..."; exit 1; }
    herramienta_ros "$(command -v colcon)" build --packages-select irb120_celda_msgs --cmake-args -DBUILD_TESTING=OFF -DPython3_EXECUTABLE="$py" \
      -DPython3_INCLUDE_DIR="$inc" -DPython3_LIBRARY="$(ls /usr/lib/x86_64-linux-gnu/libpython3.12.so* | head -1)" \
      -DPython3_NumPy_INCLUDE_DIR="$("$py" -c 'import numpy; print(numpy.get_include())')" ;;
  presentacion)
    # 15/12: PRESENTACIÓN en UN comando, UNA terminal y SIN «si»: red → cámara (ArUco en segundos o calibración rápida con el
    # robot) → vista CW → fondo → ciclo automático caja → recipiente. Una sola confirmación al inicio (escribir AUTO).
    #   ./brazo.sh presentacion [--velocidad N]   robot real (contraseña RWS una vez; «Iniciar» en el FlexPendant si RAPID estaba parado)
    #   ./brazo.sh presentacion --ensayo          lo mismo simulado: sin robot ni cámara, caja fija, carpeta temporal
    #   --velocidad-agarre N                      bajada a la caja y agarre (por defecto 5 %, nunca más que --velocidad)
    #   --plc                                     el PLC avisa «caja detenida» (TCP 2000) y el robot actúa (con --ensayo: PLC simulado)
    perfil_p="$here/../salidas/vision/sesion_cw/perfil.yaml"; vel=15; viaje=""; agarre=5; ensayo=0; plc=(); prev=""
    for a in "$@"; do
      [[ "$prev" == --perfil ]] && perfil_p="$a"; [[ "$prev" == --velocidad ]] && vel="$a"; [[ "$prev" == --velocidad-viaje ]] && viaje="$a"; [[ "$prev" == --velocidad-agarre ]] && agarre="$a"
      [[ "$a" == --ensayo ]] && ensayo=1; [[ "$a" == --plc ]] && plc+=(--plc); [[ "$a" == --pinza-vacia ]] && plc+=(--pinza-vacia); prev="$a"
    done
    [[ -n "$viaje" ]] || viaje=$(( vel * 2 > 30 ? 30 : vel * 2 ))      # por el aire, el doble (máximo 30)
    export PYTHONDONTWRITEBYTECODE=1
    export PYTHONPATH="$here/src/irb120_vision:$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    py="${ROS_PY312:-$HOME/ros_py312/bin/python}"
    if [[ $ensayo == 1 ]]; then
      tmp="$(mktemp -d)"; d="$(dirname "$perfil_p")"
      cp "$perfil_p" "$d/cinta_base.yaml" "$d/camara_robot.yaml" "$d/recuadro_cw.yaml" "$tmp/"
      echo "ENSAYO automático sin robot ni cámara (carpeta $tmp). Ctrl-C para salir."
      exec "$py" -m irb120_vision.mover_cola --perfil "$tmp/perfil.yaml" --simulado --presentacion --pose-fija 531 96 2.7 "${plc[@]}"
    fi
    fuser -k 8091/tcp >/dev/null 2>&1 || true            # una vista CW anterior tendría la cámara ocupada
    if ! "$py" -c "import socket; socket.create_connection(('192.168.125.1', 80), 2)" 2>/dev/null; then
      echo "SIN RED con el robot (192.168.125.1). Revisa el cable; si falta la IP de la PC:"
      echo "    sudo ip addr add 192.168.125.69/24 dev enx00e04c36006d"
      exit 1
    fi
    echo "=================== PRESENTACIÓN: modo AUTOMÁTICO ==================="
    echo " El robot se moverá SOLO (sin «si»): verificación, agarre, recipiente y vuelta al reposo, caja tras caja."
    echo " Siguen activas todas las comprobaciones; ante cualquier fallo se DETIENE. Velocidad $vel % cerca de la caja, $viaje % por el aire."
    echo " Antes de seguir: llave en AUTO, Motors ON, la CW VACÍA y NADIE dentro del alcance del brazo."
    echo " Parar el robot: Stop o paro de emergencia (Ctrl-C en la PC NO lo detiene)."
    read -r -p " Escribe AUTO para empezar: " r
    [[ "$r" == AUTO ]] || { echo "Cancelado."; exit 1; }
    exec "$py" -m irb120_vision.mover_cola --perfil "$perfil_p" --modulo v4 --velocidad "$vel" --velocidad-viaje "$viaje" --velocidad-agarre "$agarre" --presentacion "${plc[@]}" ;;
  vision-inicio)
    # 15/12: UN comando para arrancar la cámara: revisa red, cámara y ArUco y decide entre vision-preparar (sin robot) y
    # vision-recalibrar (con la cola abierta). Ver irb120_vision/inicio_vision.py.
    export PYTHONDONTWRITEBYTECODE=1
    export PYTHONPATH="$here/src/irb120_vision:$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    rc=0; "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_vision.inicio_vision "$@" || rc=$?   # set -e: no cortar con 10
    case $rc in
      0)  exec "$here/brazo.sh" vision-preparar "$@" ;;
      10) exec "$here/brazo.sh" vision-recalibrar "$@" ;;
      *)  exit $rc ;;
    esac ;;
  vision-preparar)
    # 15/12: lo de todos los días, SIN robot: ubica la cámara con los ArUco registrados y abre la visión (con autocalibración).
    # Si no se ven >= 3 marcadores registrados o el error es grande, no abre nada: hace falta ./brazo.sh vision-recalibrar.
    perfil_p=""; prev=""
    for a in "$@"; do [[ "$prev" == --perfil ]] && perfil_p="$a"; prev="$a"; done
    [[ -n "$perfil_p" ]] || { echo 'Uso: ./brazo.sh vision-preparar --perfil ../salidas/vision/sesion_cw/perfil.yaml'; exit 2; }
    echo "== Ubicando la cámara con los ArUco (sin robot)"
    sesion_d="$(cd "$(dirname "$perfil_p")" && pwd)"; cal_antes="$(mktemp --suffix=.yaml)"
    cp "$sesion_d/cinta_base.yaml" "$cal_antes" 2>/dev/null || cal_antes=""
    if "$here/brazo.sh" vision aruco recalibrar --perfil "$perfil_p" --escribir; then
      if [[ -n "$cal_antes" ]]; then        # recuadro y fondo de la CW siguen a la cámara (por base_link y por la cinta)
        PYTHONPATH="$here/src/irb120_vision:$here/src/irb120_control:$here/src/irb120_conexion" \
          "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_vision.recalibrar_camara --perfil "$perfil_p" --seguir-desde "$cal_antes"
      fi
    else
      echo
      echo "NO se pudo ubicar la cámara con los ArUco. Con la cola abierta y la CW vacía:"
      echo "    ./brazo.sh vision-recalibrar --perfil $perfil_p"
      exit 1
    fi
    echo "== Visión CW (http://127.0.0.1:8091)"
    exec "$here/brazo.sh" vision cw "$@" ;;
  vision-recalibrar)
    # 15/12: recalibración cámara↔robot con un comando (fondo, archivo, 27 posturas por la cola, puntas, resolver)
    export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
    export PYTHONPATH="$here/src/irb120_vision:$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_vision.recalibrar_camara "$@" ;;
  vision-evaluar-cw)
    export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
    export PYTHONPATH="$here/src/irb120_vision:$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
    exec "${ROS_PY312:-$HOME/ros_py312/bin/python}" -m irb120_vision.evaluar_cw "$@" ;;
  vision-ros)
    source /opt/ros/jazzy/setup.bash
    if [[ -f "$here/install/local_setup.bash" ]]; then
      source "$here/install/local_setup.bash"
    fi
    herramienta_ros /opt/ros/jazzy/bin/ros2 "$@" ;;
  pruebas)
    export PYTHONDONTWRITEBYTECODE=1
    export PYTHONPATH="$here/src/irb120_control:$here/src/irb120_conexion:$here/src/irb120_vision${PYTHONPATH:+:$PYTHONPATH}"
    py="${ROS_PY312:-$HOME/ros_py312/bin/python}"; [[ -x "$py" ]] || py=python3
    cd "$here"
    "$py" -m unittest discover -s src/irb120_control/test -p 'test_r[we]*.py' \
      && "$py" -m unittest discover -s src/irb120_control/test -p 'test_panel*.py' \
      && "$py" -m unittest discover -s src/irb120_control/test -p 'test_sesion.py' \
      && "$py" -m unittest discover -s src/irb120_control/test -p 'test_trayectorias.py' \
      && /usr/bin/python3 -m unittest discover -s src/irb120_control/test -p 'test_analisis.py' \
      && /usr/bin/python3 -m unittest discover -s src/irb120_control/test -p 'test_estudio*.py' \
      && "$py" -m unittest discover -s src/irb120_control/test -p 'test_plc.py' \
      && "$py" -m unittest discover -s src/irb120_control/test -p 'test_celda.py' \
      && "$py" -m unittest discover -s src/irb120_control/test -p 'test_celda_profinet*.py' \
      && "$py" -m unittest discover -s src/irb120_control/test -p 'test_celda_vision.py' \
      && "$py" -m unittest discover -s src/irb120_control/test -p 'test_tablero.py' \
      && "$py" -m unittest discover -s src/irb120_control/test -p 'test_tablero_api.py' \
      && "$py" -m unittest discover -s src/irb120_control/test -p 'test_tablero_hito2.py' \
      && "$py" -m unittest discover -s src/irb120_control/test -p 'test_tablero_control.py' \
      && "$py" -m unittest discover -s src/irb120_control/test -p 'test_diagnostico_irc5.py' \
      && "$py" -m unittest discover -s src/irb120_control/test -p 'test_egm*.py' \
      && "$py" -m unittest discover -s src/irb120_control/test -p 'test_vision_seguimiento.py' \
      && (source /opt/ros/jazzy/setup.bash && "$py" -m unittest discover -s src/irb120_vision/test -p 'test_*.py') ;;
  *) echo "Comando desconocido: $cmd"; echo; ayuda; exit 2 ;;
esac
