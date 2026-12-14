#!/usr/bin/env bash
# Sistema completo de la celda con visión: calibración de la cámara con ArUco, RViz + panel, nodos de la celda,
# PLC (simulado o real) y visión CW. Un solo comando:
#
#   ./sistema.sh                 simulación (por defecto): robot y PLC simulados, cámara simulada con fotos reales
#   ./sistema.sh --camara-real   simulación, pero con la PS Eye conectada
#   ./sistema.sh --real          mesa real: IRC5 (RWS), PLC S7-1200 y PS Eye  (pide la contraseña RWS al final)
#
# Otras opciones: --sin-calibrar (salta la ventana de ArUco), --cajas "x,y,yaw,color" ... (guion de la cámara
# simulada), --perfil P, --sin-navegador.  Ctrl-C cierra todo lo que se abrió.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$here"
modo=simulado; camara=sim; calibrar=1; navegador=1; cajas=()
perfil="$here/../salidas/vision/sesion_cw/perfil.yaml"
while [[ $# -gt 0 ]]; do
  case "$1" in
    --real) modo=real; camara=real ;;
    --camara-real) camara=real ;;
    --sin-calibrar) calibrar=0 ;;
    --sin-navegador) navegador=0 ;;
    --perfil) perfil="$(realpath "${2:?Falta el archivo de --perfil}")"; shift ;;
    --cajas) shift; while [[ $# -gt 0 && "$1" != --* ]]; do cajas+=("$1"); shift; done; continue ;;
    -h|--help) sed -n '2,12p' "$0"; exit 0 ;;
    *) echo "Opción desconocida: $1 (usa --help)"; exit 2 ;;
  esac
  shift
done
sesion="$(dirname "$perfil")"
py="${ROS_PY312:-$HOME/ros_py312/bin/python}"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
export PYTHONPATH="$here/src/irb120_vision:$here/src/irb120_control:$here/src/irb120_conexion${PYTHONPATH:+:$PYTHONPATH}"
log="$here/../salidas/sistema/$(date +%Y%m%d_%H%M%S)"; mkdir -p "$log"
procesos=()
cerrar() {
  if (( ${#procesos[@]} )); then
    echo; echo "Cerrando: ${procesos[*]}"
    curl -s -m 2 -X POST http://127.0.0.1:8091/salir >/dev/null 2>&1 || true
    kill "${procesos[@]}" 2>/dev/null || true; wait "${procesos[@]}" 2>/dev/null || true
  fi
}
trap cerrar EXIT; trap 'exit 130' INT; trap 'exit 143' TERM
abrir() { [[ $navegador == 1 ]] && (xdg-open "$1" >/dev/null 2>&1 &) || true; }
esperar_web() { for _ in $(seq 1 40); do curl -s -m 1 "$1" >/dev/null 2>&1 && return 0; sleep 0.5; done; return 1; }
paso() { echo; echo "== $*"; }

paso "1/5 Comprobaciones ($modo, cámara $camara)"
for f in perfil.yaml cinta_base.yaml camara_robot.yaml marcadores_aruco.yaml recuadro_cw.yaml referencia_camara.png; do
  [[ -f "$sesion/$f" ]] || { echo "   FALTA $sesion/$f"; exit 2; }
done
grep -q '^estado: medida' "$sesion/cinta_base.yaml" || echo "   AVISO: cinta_base.yaml no está «medida»: el robot real quedará bloqueado"
echo "   Calibración: $(grep -E '^fecha|^notas' "$sesion/cinta_base.yaml" | tr '\n' ' ' | cut -c1-150)"
libre=$(free -m | awk '/^Mem/ {print $7}'); echo "   RAM disponible: ${libre} MB"; (( libre > 1500 )) || echo "   AVISO: poca RAM; cierra el navegador o el Estudio"
dispositivo=$("$py" -c "import yaml,sys; print(yaml.safe_load(open(sys.argv[1]))['captura']['dispositivo'])" "$perfil")
if [[ $camara == real && ! -e "$dispositivo" ]]; then echo "   FALTA la cámara $dispositivo (conéctala o quita --camara-real)"; exit 2; fi
if [[ $modo == real ]]; then
  "$here/brazo.sh" enlace || { echo "   Sin enlace con el IRC5"; exit 2; }
  ping -c1 -W1 192.168.125.30 >/dev/null 2>&1 && echo "   PLC 192.168.125.30: responde" || echo "   AVISO: el PLC (192.168.125.30) no responde"
fi

paso "2/5 Cámara"
vision_fuente=()
if [[ $camara == sim ]]; then
  ras="$sesion/sim_camara"
  if [[ ${#cajas[@]} -gt 0 || ! -d "$ras" ]]; then
    "$py" -m irb120_vision.camara_sim --perfil "$perfil" ${cajas[@]+--cajas "${cajas[@]}"} --salida "$ras"
  else
    echo "   Ráfaga simulada existente: $ras ($(ls "$ras"/cuadro_*.png | wc -l) cuadros). Para otro guion: --cajas \"x,y,yaw,color\" ..."
  fi
  balance=$("$py" -c "import yaml,sys; print(' '.join(str(v) for v in yaml.safe_load(open(sys.argv[1]))['fotometria']['balance_bgr']))" "$perfil")
  vision_fuente=(--rafaga "$ras" --balance $balance)
  calib_fuente=(--imagen "$ras/cuadro_0000.png" --imagen "$ras/cuadro_0060.png")
else
  echo "   PS Eye: $dispositivo"
  calib_fuente=()
fi

if [[ $calibrar == 1 ]]; then
  paso "3/5 Calibración de la cámara con ArUco (ventana http://127.0.0.1:8092)"
  "$py" -m irb120_vision.aruco_vivo --perfil "$perfil" ${calib_fuente[@]+"${calib_fuente[@]}"} > "$log/aruco_vivo.log" 2>&1 &
  pid_aruco=$!; procesos+=("$pid_aruco")
  if esperar_web http://127.0.0.1:8092/estado; then
    abrir http://127.0.0.1:8092
    echo "   Acomoda la cámara hasta que los ArUco (verdes) caigan sobre sus marcas amarillas y pulsa «Recalibrar y guardar»."
    read -r -p "   Enter para seguir (la ventana se cierra y libera la cámara)... " _
  else
    echo "   La ventana de ArUco no arrancó (ver $log/aruco_vivo.log); sigo con la calibración guardada"
  fi
  kill "$pid_aruco" 2>/dev/null || true; wait "$pid_aruco" 2>/dev/null || true
  procesos=("${procesos[@]/$pid_aruco}")
else
  paso "3/5 Calibración: se usa la guardada (--sin-calibrar)"
fi

paso "4/5 Celda (RViz + panel + nodos + PLC)"
if [[ $modo == simulado ]]; then
  "$here/brazo.sh" celda --simulado --color camara > "$log/celda.log" 2>&1 &
  procesos+=("$!")
  echo "   Celda simulada: RViz y panel se abren solos (dominio 121). Registro: $log/celda.log"
  dominio=()
else
  "$here/brazo.sh" celda --color camara > "$log/celda.log" 2>&1 &
  procesos+=("$!")
  echo "   Lado robot de la celda (dominio 120). Registro: $log/celda.log"
  dominio=(--dominio 120)
fi
sleep 3

paso "5/5 Visión CW (http://127.0.0.1:8091)"
sim=(); [[ $modo == simulado ]] && sim=(--simulado)
"$here/brazo.sh" vision cw --perfil "$perfil" --rviz ${sim[@]+"${sim[@]}"} ${dominio[@]+"${dominio[@]}"} ${vision_fuente[@]+"${vision_fuente[@]}"} > "$log/vision.log" 2>&1 &
procesos+=("$!")
esperar_web http://127.0.0.1:8091/estado || echo "   La visión no responde todavía (ver $log/vision.log)"

paso "Tablero web (http://127.0.0.1:8095, solo lectura)"
dom=(--simulado); [[ $modo == real ]] && dom=(--real)
"$here/brazo.sh" tablero "${dom[@]}" --vision http://127.0.0.1:8091 > "$log/tablero.log" 2>&1 &
procesos+=("$!")
esperar_web http://127.0.0.1:8095/estado && abrir http://127.0.0.1:8095 || echo "   El tablero no responde todavía (ver $log/tablero.log)"

echo
echo "SISTEMA EN MARCHA ($modo). Tablero: http://127.0.0.1:8095 (principal)   Visión: http://127.0.0.1:8091   Registros: $log"
echo "En RViz: pestaña «Celda» para habilitarla; el retiro de cada caja negra pide confirmación."
if [[ $modo == real ]]; then
  echo "Abriendo el panel del robot real (pide la contraseña RWS; ServidorPC se arranca desde la PC y se pulsa «Iniciar»)."
  "$here/brazo.sh" sesion --v4   # el IRC5 tiene servidor_v4_auto (12/12)
else
  echo "Ctrl-C para cerrar todo."
  wait
fi
