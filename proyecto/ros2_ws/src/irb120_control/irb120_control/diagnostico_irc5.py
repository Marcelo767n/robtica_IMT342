"""Diagnóstico de SOLO LECTURA del IRC5 por RWS (solo GET): motores, modo, RAPID y registro de eventos.

Sirve cuando `brazo estado` o la cola fallan al leer los ejes (HTTP 400, -1073436650): el 13/12 la causa fue el evento 20032
(cuentarrevoluciones no actualizado). No escribe nada ni mueve el robot. La contraseña se pide en la terminal y no se guarda.

    brazo diagnostico-irc5 [--host 192.168.125.1]
"""
import argparse
import getpass

RUTAS = (('motores', '/rw/panel/ctrlstate', 'ctrlstate'), ('modo', '/rw/panel/opmode', 'opmode'),
         ('RAPID', '/rw/rapid/execution', 'ctrlexecstate'))


def estados(datos):
    return (datos.get('_embedded') or {}).get('_state') or []


def avisos(eventos):
    """Textos de alerta a partir del registro (lo más reciente primero), con los códigos vistos el 13/12."""
    codigos = [str(e.get('code')) for e in eventos]
    res = []
    if '20032' in codigos and ('10292' not in codigos or codigos.index('20032') < codigos.index('10292')):
        res.append('20032: CUENTARREVOLUCIONES SIN ACTUALIZAR. Alinear las marcas de los 6 ejes en manual y actualizarlos.')
    elif '10292' in codigos:
        res.append('10292: cuentarrevoluciones actualizados hace poco. Eso NO prueba que las marcas estuvieran alineadas: '
                   'comprobarlo con la verificación en alto y la cámara.')
    if '38215' in codigos:
        res.append('38215: fallo de supervisión de la batería del SMB. No apagar el controlador; avisar al encargado.')
    return res


def main(argv=None):
    ap = argparse.ArgumentParser(prog='brazo diagnostico-irc5', description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--host', default='192.168.125.1')
    ap.add_argument('--user', default='Default User')
    ap.add_argument('--eventos', type=int, default=15)
    a = ap.parse_args(argv)
    import requests
    from requests.auth import HTTPDigestAuth
    with requests.Session() as s:
        s.trust_env = False
        s.auth = HTTPDigestAuth(a.user, getpass.getpass(f'Contraseña RWS de "{a.user}" (no se guarda): '))

        def leer(ruta, **p):
            r = s.get(f'http://{a.host}{ruta}', params={'json': '1', **p}, timeout=5)
            if r.status_code == 401:
                raise SystemExit('HTTP 401: contraseña RWS incorrecta.')
            r.encoding = 'utf-8'
            try:
                return r.status_code, r.json()
            except ValueError:
                return r.status_code, {}
        try:
            for nombre, ruta, campo in RUTAS:
                cod, d = leer(ruta)
                print(f'{nombre:<8} {next((e.get(campo) for e in estados(d)), "?")}  (HTTP {cod})')
            cod, d = leer('/rw/rapid/tasks/T_ROB1/motion', resource='jointtarget')
            print(f'ejes     {"se pueden leer" if cod == 200 else "NO se pueden leer"}  (HTTP {cod})')
            cod, d = leer('/rw/rapid/modules', task='T_ROB1')
            mods = [str(e.get('name')) for e in estados(d) if e.get('name')]
            print(f'módulos  {", ".join(mods) or "no se pudo leer la lista"}  (HTTP {cod})')
            if mods:
                print('LabJointRws: ' + ('está cargado' if 'LabJointRws' in mods else 'NO ESTÁ. Cargarlo por USB: PARA_USB/LabJointRws.mod'))
            _, d = leer('/rw/elog/0', lang='es')
            eventos = estados(d)[:a.eventos]
            print(f'\nÚltimos {len(eventos)} eventos:')
            for e in eventos:
                print(f"  {e.get('tstamp', '')}  {e.get('code', '')}  {e.get('title', '')}")
            print('\n' + ('\n'.join('ATENCIÓN ' + x for x in avisos(eventos)) or 'Sin avisos conocidos en el registro.'))
        except requests.RequestException as exc:
            print(f'Sin conexión con {a.host}: {type(exc).__name__}. Revisar cable e IP (brazo enlace).')
            return 1
        finally:
            try:
                s.get(f'http://{a.host}/logout', timeout=3)
            except requests.RequestException:
                pass
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
