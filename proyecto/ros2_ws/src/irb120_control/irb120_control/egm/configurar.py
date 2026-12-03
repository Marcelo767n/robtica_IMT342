"""Dispositivo UDPUC del IRC5 para EGM, por RWS: leer, y solo si falta o no coincide, cargarlo y reiniciar.

    brazo egm-configurar [--solo-leer] [--con-modulo]

1. Lee `GET /rw/cfg/SIO/COM_TRP/instances` (solo lectura) y busca el dispositivo (ROB_1) con RemoteAdress = IP
   de la PC en la red del robot (detectada sola: interfaz local en la subred del controlador) y puerto 6510.
2. Si no coincide: respalda (`brazo respaldar`), sube SIOC_egm.cfg al HOME, lo carga con `POST /rw/cfg?action=load`
   y SOLO tras escribir «SI» reinicia el controlador (`POST /ctrl?action=restart`); espera a RWS y vuelve a leer.
Los endpoints de carga de configuración y reinicio están PENDIENTES de verificar en el IRC5 real (RW 6.12).

Códigos de salida: 0 = UDPUC correcto (o verificado tras reiniciar) · 2 = error/detenido · 3 = falta o no coincide
(con --solo-leer, o si no se escribió «SI»). `brazo egm` lo usa para decidir si sigue.
"""
import argparse
import getpass
import ipaddress
import json
from pathlib import Path
import re
import subprocess
import time

from irb120_conexion.comunicacion.lectura_rws import error_details
from irb120_conexion.nodos.lectura_articular.puente_rws import build_base_url
from irb120_control.rws_j6 import Refused

CFG_PLANTILLA = Path(__file__).resolve().parents[2] / 'rapid/egm/SIOC_egm.cfg'
INSTANCIAS = '/rw/cfg/SIO/COM_TRP/instances'
FORM = {'Content-Type': 'application/x-www-form-urlencoded'}
FRASE = 'SI'


def interfaces_locales():
    """[(nombre, ip, prefijo)] de `ip -4 -o addr` (inyectable en pruebas)."""
    salida = subprocess.run(['ip', '-4', '-o', 'addr'], capture_output=True, text=True, timeout=5).stdout
    return [(m.group(1), m.group(2), int(m.group(3)))
            for m in re.finditer(r'\d+:\s+(\S+)\s+inet\s+(\d+\.\d+\.\d+\.\d+)/(\d+)', salida)]


def detectar_ip_pc(host, interfaces=interfaces_locales):
    """IP de la interfaz local que está en la misma subred que el controlador; Refused si no hay ninguna."""
    destino = ipaddress.IPv4Address(host)
    for nombre, ip, prefijo in interfaces():
        if destino in ipaddress.IPv4Network(f'{ip}/{prefijo}', strict=False) and ip != host:
            return ip
    raise Refused(f'Ninguna interfaz de la PC está en la red de {host}: conectar el cable y esperar el DHCP '
                  '(`brazo enlace`).')


def instancias(texto):
    """[(titulo, {atributo en minúsculas: valor})] del JSON de RWS; tolerante con la forma exacta."""
    try:
        obj = json.loads(texto)
    except ValueError as exc:
        raise Refused('La configuración COM_TRP no vino en JSON.') from exc
    filas = []

    def atributos(nodo):
        salida = {}
        for valor in nodo.values():
            for a in valor if isinstance(valor, list) else []:
                if isinstance(a, dict) and 'value' in a:
                    clave = a.get('_title') or a.get('title') or a.get('name')
                    if clave:
                        salida[str(clave).lower()] = str(a['value']).strip('"')
        return salida

    def recorrer(nodo):
        if isinstance(nodo, dict):
            attrs = atributos(nodo)
            if attrs:
                filas.append((str(nodo.get('_title') or attrs.get('name') or ''), attrs))
            for hijo in nodo.values():
                recorrer(hijo)
        elif isinstance(nodo, list):
            for hijo in nodo:
                recorrer(hijo)
    recorrer(obj)
    return filas


def comprobar(filas, dispositivo, ip_pc, puerto):
    """('ok'|'ausente'|'distinto', detalle) para el dispositivo UDPUC buscado."""
    for titulo, attrs in filas:
        if (attrs.get('name') or titulo) != dispositivo:
            continue
        ip = attrs.get('remoteadress') or attrs.get('remoteaddress')
        pto = attrs.get('remoteportnumber')
        if ip == ip_pc and str(pto) == str(puerto) and attrs.get('type', 'UDPUC').upper() == 'UDPUC':
            return 'ok', f'{dispositivo}: {ip}:{pto}'
        return 'distinto', f'{dispositivo} existe con dirección remota {ip}:{pto} y se necesita {ip_pc}:{puerto}'
    return 'ausente', f'no existe el dispositivo UDPUC «{dispositivo}»'


OPCIONES = '/rw/system/options'
SISTEMA = '/rw/system'
MARCAS_EGM = ('689-1', 'externally guided motion')


def opcion_egm(sesion, base, timeout=5.):
    """¿Tiene el controlador la opción 689-1 Externally Guided Motion? Solo lectura.

    Devuelve ('si'|'no'|'desconocido', detalle). Nunca lanza: si RWS no da la lista, 'desconocido'."""
    try:
        r = sesion.get(base + OPCIONES, params={'json': '1'}, timeout=timeout, allow_redirects=False)
    except Exception as exc:
        return 'desconocido', f'no se pudo leer {OPCIONES}: {exc}'
    if r.status_code != 200:
        return 'desconocido', f'GET {OPCIONES}: HTTP {r.status_code}'
    texto = r.text.lower()
    if any(m in texto for m in MARCAS_EGM):
        linea = next((l for l in re.findall(r'"([^"]*(?:689|guided motion)[^"]*)"', r.text, re.I)), '689-1')
        return 'si', linea
    if '"option"' in texto or 'options' in texto:
        return 'no', 'la lista de opciones del controlador no incluye 689-1 Externally Guided Motion'
    return 'desconocido', 'respuesta de opciones sin formato reconocible'


def version_robotware(sesion, base, timeout=5.):
    """RobotWare del controlador (texto) o None. Solo lectura."""
    try:
        r = sesion.get(base + SISTEMA, params={'json': '1'}, timeout=timeout, allow_redirects=False)
        m = re.search(r'"rwversion(?:name)?"\s*:\s*"([^"]+)"', r.text) if r.status_code == 200 else None
        return m.group(1) if m else None
    except Exception:
        return None


def leer(sesion, base, timeout=5.):
    r = sesion.get(base + INSTANCIAS, params={'json': '1'}, timeout=timeout, allow_redirects=False)
    if r.status_code != 200:
        raise Refused(f'GET {INSTANCIAS}: HTTP {r.status_code}; {error_details(r.text)}')
    return instancias(r.text)


def generar_cfg(ip_pc, puerto, dispositivo):
    texto = CFG_PLANTILLA.read_text(encoding='utf-8').replace('<IP_PC_PENDIENTE>', ip_pc)
    texto = re.sub(r'-RemotePortNumber \d+', f'-RemotePortNumber {int(puerto)}', texto)
    return re.sub(r'-Name "[^"]*"', f'-Name "{dispositivo}"', texto)


def cargar(sesion, base, texto, accion, timeout=10.):
    """Sube SIOC_egm.cfg al HOME y lo carga (add-with-reject o add; nunca replace de todo el dominio).

    PENDIENTE (sin verificar en el RW 6.12 real): PUT /fileservice/$HOME/…, mastership «cfg» y
    POST /rw/cfg?action=load con filepath + action-type."""
    r = sesion.put(base + '/fileservice/$HOME/SIOC_egm.cfg', data=texto.encode('utf-8'), timeout=timeout,
                   allow_redirects=False)
    if r.status_code not in (200, 201, 204):
        raise Refused(f'Subir SIOC_egm.cfg: HTTP {r.status_code}; {error_details(r.text)}')
    for ruta, datos in (('/rw/mastership/cfg', {}), ):
        sesion.post(base + ruta, params={'action': 'request'}, data=datos, headers=FORM, timeout=timeout,
                    allow_redirects=False)
    try:
        r = sesion.post(base + '/rw/cfg', params={'action': 'load'}, headers=FORM, timeout=timeout,
                        data={'filepath': '$HOME/SIOC_egm.cfg', 'action-type': accion}, allow_redirects=False)
    finally:
        try:
            sesion.post(base + '/rw/mastership/cfg', params={'action': 'release'}, data={}, headers=FORM,
                        timeout=timeout, allow_redirects=False)
        except Exception:
            pass
    if r.status_code not in (200, 202, 204):
        raise Refused(f'POST /rw/cfg?action=load: HTTP {r.status_code}; {error_details(r.text)}')


def reiniciar(sesion, base, timeout=10.):
    """PENDIENTE (sin verificar en el IRC5 real): POST /ctrl?action=restart con restart-mode=restart.
    Solo se llama tras escribir «SI» en la terminal."""
    r = sesion.post(base + '/ctrl', params={'action': 'restart'}, data={'restart-mode': 'restart'}, headers=FORM,
                    timeout=timeout, allow_redirects=False)
    if r.status_code not in (200, 202, 204):
        raise Refused(f'POST /ctrl?action=restart: HTTP {r.status_code}; {error_details(r.text)}')


def esperar_rws(sesion, base, segundos=240., dormir=time.sleep, reloj=time.monotonic, sin_caida_s=60.,
                max_intentos=200):
    """Espera a que el controlador deje de responder y vuelva a responder tras el reinicio.

    Si RWS nunca deja de responder durante `sin_caida_s` (reinicio muy rápido o no visto), se da por vuelto.
    `max_intentos` acota el bucle aunque el reloj no avance (nunca un bucle sin fin)."""
    inicio = reloj()
    limite, cayo = inicio + segundos, False
    for _ in range(max_intentos):
        if reloj() >= limite:
            break
        try:
            ok = sesion.get(base + '/rw/system', timeout=3., allow_redirects=False).status_code == 200
        except Exception:
            ok = False
        if not ok:
            cayo = True
        elif cayo or reloj() - inicio >= sin_caida_s:
            return
        dormir(3.)
    raise Refused('El controlador no volvió a responder por RWS a tiempo: revisar el FlexPendant.')


def configurar(sesion, base, host, dispositivo='ROB_1', puerto=6510, ip_pc=None, solo_leer=False,
               confirmar=input, respaldar=None, dormir=time.sleep, interfaces=interfaces_locales, echo=print,
               reloj=time.monotonic):
    """Devuelve {'estado': 'ok'|'ausente'|'distinto'|'cargado'|'pendiente_reinicio'|'verificado', 'ip_pc': …}."""
    ip_pc = ip_pc or detectar_ip_pc(host, interfaces)
    echo(f'IP de la PC en la red del robot: {ip_pc}')
    rw = version_robotware(sesion, base)
    if rw:
        echo(f'RobotWare: {rw}')
    opcion, detalle_opcion = opcion_egm(sesion, base)
    echo(f'Opción EGM (689-1): {opcion} ({detalle_opcion}).')
    if opcion == 'no':
        raise Refused('El controlador NO tiene la opción 689-1 Externally Guided Motion: EGM no puede funcionar en '
                      'este robot. Seguir con el modo RWS (brazo sesion) y consultarlo con el docente.')
    estado, detalle = comprobar(leer(sesion, base), dispositivo, ip_pc, puerto)
    echo(f'Configuración UDPUC: {estado} ({detalle}).')
    if estado == 'ok' or solo_leer:
        return {'estado': estado, 'ip_pc': ip_pc, 'detalle': detalle}
    if respaldar is None:
        raise Refused('Sin respaldo previo no se escribe la configuración del controlador.')
    respaldar()      # antes de cualquier escritura de configuración
    texto = generar_cfg(ip_pc, puerto, dispositivo)
    accion = 'add-with-reject' if estado == 'ausente' else 'add'
    if estado == 'distinto':
        echo('Ya existe un dispositivo con ese nombre: se carga con «add» (no «replace», que sustituiría todo el '
             'dominio SIO). Si el controlador conserva la IP anterior, corregirla en el FlexPendant '
             '(Configuración → Comunicación → Protocolo de transmisión).')
    cargar(sesion, base, texto, accion)
    echo('SIOC_egm.cfg cargado. Para que valga hay que reiniciar el controlador.')
    respuesta = confirmar('Se va a reiniciar el controlador IRC5 (reinicio en caliente). Escriba SI para continuar: ')
    if str(respuesta).strip() != FRASE:
        echo('Sin reiniciar: la configuración quedará pendiente hasta el próximo reinicio.')
        return {'estado': 'pendiente_reinicio', 'ip_pc': ip_pc, 'detalle': detalle}
    reiniciar(sesion, base)
    esperar_rws(sesion, base, dormir=dormir, reloj=reloj)
    estado, detalle = comprobar(leer(sesion, base), dispositivo, ip_pc, puerto)
    echo(f'Tras el reinicio: {estado} ({detalle}).')
    return {'estado': 'verificado' if estado == 'ok' else estado, 'ip_pc': ip_pc, 'detalle': detalle}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--host', default='192.168.125.1')
    parser.add_argument('--user', default='Default User')
    parser.add_argument('--http-port', type=int, default=80)
    parser.add_argument('--dispositivo', default='ROB_1')
    parser.add_argument('--puerto', type=int, default=6510)
    parser.add_argument('--ip-pc', help='por defecto se detecta')
    parser.add_argument('--solo-leer', action='store_true', help='diagnóstico: no escribe nada')
    parser.add_argument('--con-modulo', action='store_true', help='también instala LabEgm si no está (motores OFF, AUTO)')
    args = parser.parse_args(argv)
    try:
        base = build_base_url(args.host, args.http_port)
    except ValueError as exc:
        parser.error(str(exc))
    import requests
    from requests.auth import HTTPDigestAuth
    from irb120_conexion.rutas import PROJECT
    from irb120_control.respaldo import DEFAULT_DIR, Respaldo
    from datetime import datetime
    password = getpass.getpass(f'Contraseña RWS de "{args.user}" (no se guarda): ')
    with requests.Session() as sesion:
        sesion.trust_env = False
        sesion.auth = HTTPDigestAuth(args.user, password)
        try:
            def respaldar():
                carpeta = DEFAULT_DIR / (datetime.now().strftime('%Y-%m-%d_%H%M') + '_antes_egm')
                Respaldo(sesion, base).save(carpeta)
                print('Respaldo previo guardado en', carpeta)
            resultado = configurar(sesion, base, args.host, args.dispositivo, args.puerto, args.ip_pc,
                                   args.solo_leer, respaldar=respaldar)
            if args.con_modulo and not args.solo_leer:
                from irb120_control.egm import rws_egm
                from irb120_control.rws_mover import Mover
                mover = Mover(sesion, base, session_factory=requests.Session)
                mover.verify_identity()
                try:
                    rws_egm.instalar_modulo(mover, PROJECT / 'salidas/control_articular/rws_mover')
                except Refused as exc:
                    print('AVISO: LabEgm no se instaló ahora:', exc,
                          '\n       (necesita AUTO, motores OFF y RAPID parado; EGM lo reintenta al activar).')
            elif args.con_modulo:
                from irb120_control.egm import rws_egm
                from irb120_control.rws_mover import Mover
                mover = Mover(sesion, base, session_factory=requests.Session)
                print('LabEgm:', rws_egm.estado_modulo(mover))
        except (Refused, requests.RequestException) as exc:
            print('DETENIDO:', exc)
            return 2
        finally:
            try:
                sesion.get(base + '/logout', timeout=2., allow_redirects=False)
            except Exception:
                pass
    return 0 if resultado['estado'] in ('ok', 'verificado') else 3


if __name__ == '__main__':
    raise SystemExit(main())
