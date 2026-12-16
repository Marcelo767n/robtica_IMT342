"""Carga LabJointRws (v4, variante AUTO) en el IRC5 por RWS cuando YA NO ESTÁ en el controlador (16/12/2026). No mueve el robot ni arranca RAPID.

    brazo cargar-robot

Exige llave AUTO, RAPID detenido y motores apagados. Sube el archivo a HOME: del controlador, carga el módulo en T_ROB1 y lo vuelve a leer para
comprobar la huella. No borra ni cambia los módulos de otros grupos. Si LabJointRws existe y se puede leer, no hace nada (para cambiar de
versión: `brazo instalar-auto --modulo v4`); si existe pero el controlador no lo puede leer, pregunta antes de reemplazarlo."""
import argparse
import getpass
import time

from irb120_conexion.comunicacion.lectura_rws import error_details
from irb120_control.rws_j6 import (MASTERSHIP, MODULE, SERVER_V4_AUTO_SHA256, SERVER_V4_CANDIDATE, TASK, Client, Refused, measured_target,
                                   module_label, source_fingerprint)

ARCHIVO = 'LabJointRws_v4_auto.mod'
FORM = {'Content-Type': 'application/x-www-form-urlencoded'}


def texto_v4_auto():
    t = SERVER_V4_CANDIDATE.read_text(encoding='utf-8').replace('permitirAuto := FALSE;', 'permitirAuto := TRUE;')
    if source_fingerprint(t) != SERVER_V4_AUTO_SHA256:
        raise Refused('El archivo local de la v4 cambió: no se carga.')
    return t


def nombres(c):
    return sorted(str(r['name']) for r in c.read('/rw/rapid/modules', task=TASK) if r.get('name'))


def cargar(c, preguntar=input, decir=print):
    texto = texto_v4_auto()
    decir('1/4 Leyendo el robot (puede tardar si acaba de reiniciar)...')
    c.verify_identity()
    decir('2/4 Leyendo la lista de programas...')
    antes = nombres(c)
    decir('Módulos en el robot: ' + ', '.join(antes))
    reemplazar = False
    if MODULE in antes:
        decir('    Leyendo LabJointRws...')
        try:
            version = module_label(source_fingerprint(c.module_source()))
        except Refused as exc:
            decir(f'{MODULE} está en la lista pero el controlador no lo puede leer ({exc}).')
            if preguntar(f'¿Reemplazar SOLO {MODULE} por la v4 de anoche? Escribe SI: ').strip().upper() != 'SI':
                raise Refused('Cancelado: no se cambió nada.') from exc
            reemplazar = True
        else:
            decir(f'{MODULE} ya está cargado y se lee bien: {version}. No hace falta cargarlo.')
            return version
    if c.assert_stopped_off()['opmode'] != 'AUTO':
        raise Refused('La llave tiene que estar en AUTO (con motores apagados y RAPID detenido).')

    def pedir(metodo, ruta, ok, que, **k):
        r = c.session.request(metodo, c.base + ruta, timeout=40, allow_redirects=False, **k)
        if r.status_code not in ok:
            raise Refused(f'{que}: HTTP {r.status_code}; {error_details(r.text)}')
    decir('3/4 Subiendo el archivo...')
    pedir('PUT', '/fileservice/$HOME/' + ARCHIVO, (200, 201, 204), 'subir el archivo', data=texto.replace('\n', '\r\n').encode('ascii'),
          headers={'Content-Type': 'text/plain'})
    decir('4/4 Cargando y comprobando...')
    tomado = False
    try:
        pedir('POST', MASTERSHIP, (200, 204), 'pedir permiso de edición', params={'action': 'request'}, headers=FORM)
        tomado = True
        pedir('POST', '/rw/rapid/tasks/' + TASK, (200, 201, 204), 'cargar el módulo', params={'action': 'loadmod'},
              data={'modulepath': 'HOME:/' + ARCHIVO, 'replace': 'true' if reemplazar else 'false'}, headers=FORM)
    finally:
        if tomado:
            try:
                pedir('POST', MASTERSHIP, (200, 204, 403), 'soltar el permiso', params={'action': 'release'}, headers=FORM)
            except Exception as exc:
                decir(f'AVISO: {exc}')
    version = module_label(source_fingerprint(c.module_source()))
    if version != 'servidor_v4_auto':
        raise Refused(f'El módulo quedó cargado pero no coincide con la v4 ({version}): no lo uses.')
    faltan = set(antes) - set(nombres(c))
    if faltan:
        raise Refused(f'Cargado, pero ya no aparecen otros módulos: {", ".join(sorted(faltan))}. Avisar al encargado.')
    decir('LISTO: LabJointRws v4 cargado y comprobado (servidor_v4_auto). Los otros programas siguen igual.')
    return version


def main(argv=None):
    ap = argparse.ArgumentParser(prog='brazo cargar-robot', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--host', default='192.168.125.1')
    ap.add_argument('--user', default='Default User')
    a = ap.parse_args(argv)
    import requests
    from requests.auth import HTTPDigestAuth
    with requests.Session() as s:
        s.trust_env = False
        s.auth = HTTPDigestAuth(a.user, getpass.getpass(f'Contraseña RWS de "{a.user}" (no se guarda; NO se ve al escribir): '))
        c = Client(s, f'http://{a.host}', 30.)
        try:
            for intento in range(4):          # recién reiniciado, el controlador contesta pero tarda
                try:
                    c.verify_identity()
                    break
                except requests.RequestException:
                    print('El robot todavía no contesta; espero...')
                    time.sleep(5)
            cargar(c)
            try:
                q = measured_target(c.read('/rw/rapid/tasks/T_ROB1/motion', resource='jointtarget'))[0]
                print('Ejes que dice el robot: ' + '  '.join(f'J{i} {v:.2f}' for i, v in enumerate(q, 1)))
                print('COMPRUEBA que las marcas de los 6 ejes coinciden con esos ángulos antes de INICIAR (se reinició y la batería del SMB falla).')
            except Refused as exc:
                print(f'OJO: no se pueden leer los ejes ({exc}). Cuentarrevoluciones sin actualizar: NO mover hasta alinear las marcas y actualizarlos.')
        except (Refused, requests.RequestException) as exc:
            print('NO SE CARGÓ:', exc)
            print('Alternativa: por USB con PARA_USB/LabJointRws.mod (FlexPendant → Editor de programas → Módulos → Cargar módulo).')
            return 2
        finally:
            try:
                s.get(f'http://{a.host}/logout', timeout=3)
            except requests.RequestException:
                pass
    print('Ahora: Motors ON y, en el panel, Verificar → INICIAR.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
