"""LabEgm en el IRC5 por RWS: instalar el módulo, pedir/soltar EGM y poner el puntero de programa.

Funciones sueltas sobre un `Mover` (rws_mover.py); no se toca la ruta de LabJointRws. Los endpoints nuevos
(fileservice PUT + `loadmod`, `execution?action=stop`) están PENDIENTES de verificar en el IRC5 real (RW 6.12).
"""
import hashlib
from pathlib import Path
import re
import time
from urllib.parse import unquote

from irb120_conexion.comunicacion.lectura_rws import error_details
from irb120_control.rws_j6 import Refused, TASK, MASTERSHIP, MODULE_TEXT_MAX, single
from irb120_control.rws_mover import FORM, PCP, SERVER_MODULE, SERVER_ROUTINE

MODULO, RUTINA = 'LabEgm', 'ServidorEgm'
CANDIDATO = Path(__file__).resolve().parents[2] / 'rapid/egm/LabEgm.mod'
BASE = f'/rw/rapid/symbol/data/RAPID/{TASK}/{MODULO}/'
RUTA_MODULO = f'/rw/rapid/modules/{MODULO}'
ARCHIVO_HOME = '$HOME/LabEgm.mod'
PERS_INICIAL = {'pcEgmPedir': 'FALSE', 'rbEgmEstado': '0', 'rbEgmCiclos': '0', 'pcEgmDispositivo': '"ROB_1"'}
_PERS = re.compile(r'(PERS\s+\w+\s+(' + '|'.join(PERS_INICIAL) + r')\s*:=\s*)[^;]*;')


def huella(texto):
    """SHA-256 del módulo sin CRLF ni los valores actuales de sus PERS (el controlador los escribe en el texto)."""
    texto = texto.replace('\r\n', '\n').replace('\r', '\n').strip()
    texto = _PERS.sub(lambda m: m.group(1) + PERS_INICIAL[m.group(2)] + ';', texto)
    return hashlib.sha256(texto.encode()).hexdigest()


def candidato():
    texto = CANDIDATO.read_text(encoding='utf-8')
    if len(texto) > MODULE_TEXT_MAX:
        raise Refused(f'LabEgm tiene {len(texto)} caracteres: RWS lo cortaría a 5000 (máximo {MODULE_TEXT_MAX}).')
    return texto


def _permitir(mover):
    mover.extra_reads |= {BASE + 'pcEgmPedir', BASE + 'rbEgmEstado', BASE + 'rbEgmCiclos', RUTA_MODULO}


def texto_modulo(mover, nombre=MODULO):
    """Texto del módulo cargado, o None si no está cargado. Lee el temporal de RWS como rws_j6.resolve_module_text."""
    _permitir(mover)
    nombres = [single([fila], 'name') for fila in mover.read('/rw/rapid/modules', task=TASK)]
    if nombre not in nombres:
        return None
    for fila in mover.read(RUTA_MODULO, resource='module-text', task=TASK):
        if 'module-text' in fila:
            return fila['module-text']
        ruta = unquote(fila.get('file-path', '')).strip('"')
        if not re.fullmatch(r'/hd0a/TEMP[A-Za-z0-9_.-]+', ruta):
            continue
        for recurso in ('/fileservice' + ruta, '/fileservice/' + ruta):
            r = mover.session.get(mover.base + recurso, timeout=mover.timeout, allow_redirects=False)
            if r.status_code == 200:
                return r.content.decode('utf-8-sig', errors='replace')
    raise Refused('No se pudo leer el texto de LabEgm.')


def estado_modulo(mover):
    """'instalado' (coincide con rapid/egm/LabEgm.mod), 'distinto' o 'ausente'."""
    texto = texto_modulo(mover)
    if texto is None:
        return 'ausente'
    return 'instalado' if huella(texto) == huella(candidato()) else 'distinto'


def _post(mover, ruta, params, datos, esperado, descripcion):
    r = mover.session.post(mover.base + ruta, params=params, data=datos, headers=FORM,
                           timeout=mover.timeout, allow_redirects=False)
    mover.record(event='egm', path=ruta, action=params.get('action'), http_status=r.status_code)
    if r.status_code not in esperado:
        raise Refused(f'{descripcion}: HTTP {r.status_code}; {error_details(r.text)}')
    return r


def instalar_modulo(mover, directorio, echo=print):
    """Instala o actualiza LabEgm (motores OFF, RAPID parado, AUTO). No reinstala si ya coincide.

    Devuelve 'ya_instalado', 'cargado' (no existía: PUT en $HOME + loadmod) o 'actualizado' (set-module-text)."""
    texto = candidato()
    actual = texto_modulo(mover)
    if actual is not None and huella(actual) == huella(texto):
        echo('LabEgm ya está instalado y coincide: no se reinstala.')
        return 'ya_instalado'
    mover.assert_stopped_off()
    estado = mover.status()
    if estado['opmode'] != 'AUTO':
        raise Refused('Instalar LabEgm requiere modo AUTO, motores apagados y RAPID detenido.')
    directorio.mkdir(parents=True, exist_ok=True)
    if actual is not None:
        (directorio / 'LabEgm_anterior.mod').write_text(actual, encoding='utf-8')
    retenido = False
    try:
        _post(mover, MASTERSHIP, {'action': 'request'}, {}, (200, 204), 'mastership')
        retenido = True
        if actual is None:
            r = mover.session.put(mover.base + '/fileservice/' + ARCHIVO_HOME, data=texto.encode('utf-8'),
                                  timeout=mover.timeout, allow_redirects=False)
            if r.status_code not in (200, 201, 204):
                raise Refused(f'Subir LabEgm.mod: HTTP {r.status_code}; {error_details(r.text)}')
            _post(mover, f'/rw/rapid/tasks/{TASK}', {'action': 'loadmod'},
                  {'modulepath': ARCHIVO_HOME, 'replace': 'false'}, (200, 204), 'cargar LabEgm')
            accion = 'cargado'
        else:
            _post(mover, RUTA_MODULO, {'task': TASK, 'action': 'set-module-text'}, {'text': texto}, (200, 204),
                  'actualizar LabEgm')
            accion = 'actualizado'
    finally:
        if retenido:
            try:
                _post(mover, MASTERSHIP, {'action': 'release'}, {}, (200, 204, 403), 'liberar mastership')
            except Exception:
                pass
    leido = texto_modulo(mover)
    if leido is None or huella(leido) != huella(texto):
        raise Refused('LabEgm no coincide tras instalarlo (huella o longitud): no arrancar; revisar el módulo.')
    echo(f'LabEgm {accion} y verificado (huella {huella(leido)[:12]}…, {len(texto)} caracteres).')
    return accion


def escribir_pedir(mover, valor):
    """pcEgmPedir := TRUE/FALSE con lectura de vuelta."""
    _permitir(mover)
    mover.rmmp.keep()
    texto = 'TRUE' if valor else 'FALSE'
    _post(mover, BASE + 'pcEgmPedir', {'action': 'set'}, {'value': texto}, (200, 204), 'escribir pcEgmPedir')
    leido = str(single(mover.read(BASE + 'pcEgmPedir'), 'value')).strip().upper()
    if leido != texto:
        raise Refused(f'La lectura de vuelta de pcEgmPedir ({leido}) no coincide.')


def estado_rapid(mover):
    """rbEgmEstado: 0 espera, 1 activo, 2 error de comunicación, 3 otro error."""
    _permitir(mover)
    return int(float(single(mover.read(BASE + 'rbEgmEstado'), 'value')))


def ciclos_rapid(mover):
    """rbEgmCiclos: veces que LabEgm entró en EGMRunJoint (sube mientras EGM está activo)."""
    _permitir(mover)
    return int(float(single(mover.read(BASE + 'rbEgmCiclos'), 'value')))


def poner_pp(mover, modulo=SERVER_MODULE, rutina=SERVER_ROUTINE, echo=print):
    """Puntero de programa a modulo/rutina (sin arrancar), con comprobación."""
    retenido = False
    try:
        _post(mover, MASTERSHIP, {'action': 'request'}, {}, (200, 204), 'mastership')
        retenido = True
        _post(mover, PCP, {'action': 'set-pp-routine'},
              {'module': modulo, 'routine': rutina, 'userlevel': 'false'}, (200, 204), 'PP a rutina')
        fila, valores = mover.pointer()
        if modulo not in valores or rutina not in valores:
            raise Refused(f'El PP no quedó en {modulo}/{rutina} ({fila}).')
        echo(f'PP en {modulo}/{rutina}.')
    finally:
        if retenido:
            try:
                _post(mover, MASTERSHIP, {'action': 'release'}, {}, (200, 204, 403), 'liberar mastership')
            except Exception:
                pass


def detener_rapid(mover):
    """Parada normal de RAPID (stop). No apaga motores. PENDIENTE de verificar en el IRC5 real."""
    _post(mover, '/rw/rapid/execution', {'action': 'stop'}, {'stopmode': 'stop', 'usetsp': 'normal'}, (200, 204),
          'detener RAPID')


def esperar_parado(mover, segundos=10., dormir=time.sleep):
    """Espera a que RAPID quede detenido (p. ej. tras pcFin = 1 de ServidorPC)."""
    limite = time.monotonic() + segundos
    while time.monotonic() < limite:
        if mover.status()['execution'] == 'stopped':
            return
        dormir(.3)
    raise Refused('RAPID no se detuvo a tiempo: pulsar Stop en el FlexPendant y repetir.')
