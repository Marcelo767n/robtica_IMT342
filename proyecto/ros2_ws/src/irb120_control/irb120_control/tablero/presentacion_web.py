"""Botón INICIAR del tablero (16/12): verifica TODO y lanza la presentación automática (servicio «presentacion»).

Verificación (cada ítem: ok | aviso | error; con un «error» no se lanza nada):
  red y equipos   IP de la PC, ping al IRC5 y al PLC, cámara conectada, RAM     (diagnóstico de la vista Control)
  robot por RWS   contraseña válida, módulo servidor_v4_auto, llave en AUTO, motores ON, qué corre RAPID
  procesos        nada más usando la cámara o el robot (visión CW, celda, otra cola)
  operador        confirmó «CW vacía y nadie dentro del alcance»
La contraseña solo se usa para la comprobación y se pasa al servicio por su entrada estándar: no se guarda ni se registra.
"""
import subprocess

IP_ROBOT = '192.168.125.1'


def _item(id, titulo, estado, texto, ayuda=''):
    return {'id': id, 'titulo': titulo, 'estado': estado, 'texto': texto, 'ayuda': ayuda, 'comando': ''}


def estado_robot(clave, usuario='Default User', host=IP_ROBOT):
    """Ítems del robot leídos por RWS (solo lectura)."""
    import requests
    from requests.auth import HTTPDigestAuth
    from irb120_control.rws_mover import Mover
    items = []
    with requests.Session() as s:
        s.trust_env = False
        s.auth = HTTPDigestAuth(usuario, clave)
        try:
            m = Mover(s, f'http://{host}', session_factory=requests.Session, modulo='v4')
            ident = m.connect()
            if m.is_v6():
                m.modulo = 'v6'
            st = m.status()
        except Exception as exc:
            texto = str(exc)
            if '/rw/rapid/modules/LabJointRws' in texto:      # 16/12: la contraseña ya pasó; falla el programa, no la red
                return [_item('rws', 'Conexión RWS', 'ok', 'contraseña correcta'),
                        _item('modulo', 'Módulo RAPID', 'error', 'no se puede leer LabJointRws (' + texto[-60:] + ')',
                              'Mirar si sigue cargado: ./ros2_ws/brazo.sh diagnostico-irc5. Si no está: PARA_USB/LabJointRws.mod por el FlexPendant.')]
            mal = '401' in texto or 'autoriz' in texto.lower() or 'auth' in texto.lower()
            red = any(k in texto for k in ('Max retries', 'timed out', 'Timeout', 'refused', 'unreachable'))
            return [_item('rws', 'Conexión RWS', 'error', 'contraseña incorrecta' if mal else ('el robot no responde por la red' if red
                          else texto[:120]), 'Revisa la contraseña de «Default User»' if mal else 'Revisa el cable y la IP de la PC (arriba).')]
        items.append(_item('rws', 'Conexión RWS', 'ok', f"{ident.get('name', '?')} · RobotWare {ident.get('rwversionname', '?')}"))
        mod = st.get('module')
        items.append(_item('modulo', 'Módulo RAPID', 'ok' if mod in ('servidor_v4_auto', 'servidor_v6_auto') else 'error',
                           str(mod) + {'servidor_v4_auto': ' · con paradas', 'servidor_v6_auto': ' · movimiento continuo'}.get(mod, ''),
                           '' if mod in ('servidor_v4_auto', 'servidor_v6_auto') else 'Cargar la v4: ./brazo.sh instalar-auto --modulo v4 (llave AUTO, motores OFF).'))
        items.append(_item('modo', 'Llave del controlador', 'ok' if st.get('opmode') == 'AUTO' else 'error', str(st.get('opmode')),
                           '' if st.get('opmode') == 'AUTO' else 'Girar la llave a AUTO y confirmar en el FlexPendant.'))
        items.append(_item('motores', 'Motores', 'ok' if st.get('ctrlstate') == 'motoron' else 'error', str(st.get('ctrlstate')),
                           '' if st.get('ctrlstate') == 'motoron' else 'Pulsar el botón blanco Motors On del controlador.'))
        ejec = st.get('execution')
        donde = ''
        if ejec == 'running':
            try:
                donde = m.pointer()[1]
            except Exception:
                donde = ''
        if ejec == 'running' and 'ServidorPC' in donde and st.get('rbActivo') == 1:
            items.append(_item('rapid', 'RAPID', 'ok', 'ServidorPC activo'))
        elif ejec == 'running':
            items.append(_item('rapid', 'RAPID', 'aviso', 'corre OTRO programa' + (f' ({donde.split()[-3]})' if len(donde.split()) > 3 else ''),
                               'Al iniciar: pulsa Stop en el FlexPendant y luego «Iniciar» cuando la terminal lo pida.'))
        else:
            items.append(_item('rapid', 'RAPID', 'aviso', 'detenido', 'Al iniciar se arranca ServidorPC: pulsa «Iniciar» en el FlexPendant (2 min).'))
        if st.get('pcSeq') is not None and st.get('pcSeq') != st.get('rbSeq'):
            items.append(_item('orden', 'Orden pendiente', 'aviso', 'pcSeq ≠ rbSeq', 'Se descarta sola al arrancar ServidorPC.'))
    return items


def otros_procesos():
    """Procesos que se pelearían por la cámara o el robot y no son servicios del tablero."""
    r = subprocess.run(['pgrep', '-af', r'irb120_vision\.mover_cola|irb120_vision\.celda_ros\.nodo_|irb120_vision\.banco calibrar-robot|panel.*--auto'],
                       capture_output=True, text=True)
    return [l for l in r.stdout.splitlines() if l.strip()]


def puerto_libre(puerto=2000):
    import socket
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        s.bind(('0.0.0.0', puerto))
        return True
    except OSError:
        return False
    finally:
        s.close()


def verificar(control, clave, confirmo, plc=False):
    """→ (items, puede_lanzar). Con `plc` el PLC es obligatorio (ping y puerto 2000 libre para esperarlo)."""
    items = []
    for it in control.diagnostico()['items']:
        it = dict(it)
        if it['id'].startswith('ping_') and it['id'].endswith('30') and it['estado'] == 'error' and not plc:
            it['estado'] = 'aviso'
            it['ayuda'] = 'El PLC no responde: el ciclo con cámara funciona igual; las pruebas con el PLC necesitan su red.'
        if it['id'] == 'camara' and it['estado'] != 'ok':
            it['estado'] = 'error'                 # sin la PS Eye no hay ciclo
        items.append(it)
    ocupados = [s for s in control.servicios.estado() if s['estado'] in ('corriendo', 'iniciando', 'externo')
                and s['id'] in ('vision_cw', 'vision_sim', 'aruco', 'celda_real', 'celda_sim', 'presentacion')]
    items.append(_item('procesos', 'Cámara y robot libres', 'error' if ocupados else 'ok',
                       ('en uso por: ' + ', '.join(s['nombre'] for s in ocupados)) if ocupados else 'nada más los usa',
                       'Páralos en «Servicios» (abajo) antes de iniciar.' if ocupados else ''))
    otros = otros_procesos()
    if otros:
        items.append(_item('terminal', 'Programas abiertos en una terminal', 'error', f'{len(otros)} (cola, calibración o panel)',
                           'Ciérralos (Ctrl-C) antes de iniciar: dos programas no pueden mandar al robot.'))
    if not clave:
        items.append(_item('clave', 'Contraseña RWS', 'error', 'falta', 'Escríbela en el campo de arriba (no se guarda).'))
    else:
        try:
            items += estado_robot(clave)
        except Exception as exc:                  # sin requests o sin red
            items.append(_item('rws', 'Conexión RWS', 'error', type(exc).__name__, 'Revisa la red con el robot.'))
    if plc:
        libre = puerto_libre()
        items.append(_item('puerto', 'Puerto 2000 para el PLC', 'ok' if libre else 'error', 'libre' if libre else 'ocupado',
                           '' if libre else 'Otro programa escucha al PLC (`brazo celda`, `brazo plc` o un diagnóstico): ciérralo.'))
        items.append(_item('plc_prog', 'Programa del PLC', 'aviso', 'comunicacion_SIM.ap20 cargado, IpPC 192.168.125.69, HMI en AUTO, «Falla: sin retiro» 99999 ms',
                           'No se puede comprobar desde aquí: el enlace se ve en «Lo que hace» al iniciar («enlace con el PLC ACTIVO»).'))
    items.append(_item('operador', 'CW vacía y nadie dentro del alcance', 'ok' if confirmo else 'error',
                       'confirmado' if confirmo else 'sin confirmar', '' if confirmo else 'Marca la casilla cuando sea cierto.'))
    return items, not any(i['estado'] == 'error' for i in items)
