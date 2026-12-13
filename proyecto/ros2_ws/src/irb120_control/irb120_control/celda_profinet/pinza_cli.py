"""Herramienta de terminal de la pinza (`brazo pinza …`): encontrar la DO en el IRC5 y probarla a mano.

    brazo pinza senales                      SOLO LECTURA: lista las DO del IRC5 (para encontrar la de la pinza)
    brazo pinza estado --senal NOMBRE        SOLO LECTURA: lee el valor de la señal
    brazo pinza diagnostico --senal DO7 --red DeviceNet --dispositivo d652
                                             SOLO LECTURA: valor lógico Y físico, estado de la señal y de la unidad
    brazo pinza abrir  --senal NOMBRE        ESCRIBE la DO (pide teclear SI): mueve aire y dedos
    brazo pinza cerrar --senal NOMBRE        ESCRIBE la DO (pide teclear SI): mueve aire y dedos

Opciones: --host IP (config pinza.host) · --usuario (config pinza.usuario; la contraseña se pide y no se guarda) ·
--red/--dispositivo (por defecto la señal se pide por /rw/iosystem/signals/NOMBRE) · --config yaml ·
--cerrar-con 0|1 (config pinza.valor_cerrar, PENDIENTE: 1 por defecto). SIMPLE EFECTO: al cortar el aire o el DO la
pinza vuelve a su posición de reposo; no la pruebes con una caja ni con las manos cerca de los dedos."""
import argparse
import sys

from irb120_control.celda_profinet import config, rws_io


def _parser():
    p = argparse.ArgumentParser(prog='brazo pinza', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('accion', choices=('senales', 'estado', 'diagnostico', 'abrir', 'cerrar'))
    p.add_argument('--senal')
    p.add_argument('--host')
    p.add_argument('--usuario')
    p.add_argument('--red')
    p.add_argument('--dispositivo')
    p.add_argument('--cerrar-con', type=int, choices=(0, 1), dest='cerrar_con')
    p.add_argument('--config')
    p.add_argument('--todas', action='store_true', help='con «senales»: también las que no son DO')
    return p


def main(argv=None, sesion=None, entrada=input, salida=print):
    """Devuelve el código de salida. `sesion` (HTTP), `entrada` y `salida` se inyectan en las pruebas."""
    args = _parser().parse_args(argv)
    cfg = config.cargar(args.config)['pinza']
    host, usuario = args.host or cfg['host'], args.usuario or cfg['usuario']
    cerrar_con = cfg['valor_cerrar'] if args.cerrar_con is None else args.cerrar_con
    senal = args.senal or cfg.get('senal')
    if args.accion != 'senales' and not senal:
        salida('Falta --senal NOMBRE (la DO de la pinza está PENDIENTE: búscala con `brazo pinza senales`).')
        return 2
    from irb120_conexion.nodos.lectura_articular.puente_rws import build_base_url
    sesion = sesion or rws_io.abrir_sesion(usuario)
    cliente = rws_io.RwsIo(sesion, build_base_url(host), args.red, args.dispositivo, cfg['timeout_s'])
    try:
        if args.accion == 'senales':
            filas = [f for f in cliente.listar() if args.todas or (f['tipo'] or '').upper() == 'DO']
            salida(f'{len(filas)} señales' + ('' if args.todas else ' DO') + f' en {host} (solo lectura):')
            for f in sorted(filas, key=lambda f: f['nombre']):
                salida(f"  {f['nombre']:<28} {f['tipo'] or '?':<4} valor {f['valor'] if f['valor'] is not None else '?'}"
                       f"   red {f['red'] or '?'} / dispositivo {f['dispositivo'] or '?'}")
            return 0
        if args.accion == 'diagnostico':
            d = cliente.detalle_senal(senal)
            salida(f"{senal}: lógico lvalue={d['lvalue']}  físico pvalue={d['pvalue']}  lstate={d['lstate']}  phstate={d['phstate']}")
            try:
                u = cliente.detalle_dispositivo()
                salida('Unidad ' + f'{args.red}/{args.dispositivo}: ' + ', '.join(f'{k}={v}' for k, v in u.items()))
            except rws_io.ErrorRws as exc:
                salida(f'Unidad: no se pudo leer ({exc})')
            if str(d.get('lstate')) == 'simulated':
                salida('LA SEÑAL ESTÁ SIMULADA: escribirla no saca voltaje.')
            elif d.get('phstate') not in (None, 'valid'):
                salida('Estado físico NO válido: la tarjeta no está entregando la salida (unidad caída, sin 24 V, mal configurada).')
            elif d.get('lvalue') is not None and d.get('pvalue') is not None and str(d['lvalue']) != str(d['pvalue']):
                salida('El valor lógico y el físico NO coinciden.')
            return 0
        if args.accion == 'estado':
            valor = cliente.leer_senal(senal)
            salida(f'{senal} = {valor}  ({"cerrada" if valor == cerrar_con else "abierta"} si cerrar = {cerrar_con})')
            return 0
        valor = cerrar_con if args.accion == 'cerrar' else 1 - cerrar_con
        salida(f'Se va a ESCRIBIR {senal} = {valor} en {host} para {args.accion.upper()} la pinza. Esto mueve aire y '
               'dedos: mantén las manos lejos y NO pongas una caja. (valor_cerrar PENDIENTE de comprobar)')
        if entrada('Escribe SI para continuar: ').strip() != 'SI':
            salida('Cancelado: no se escribió nada.')
            return 1
        cliente.escribir(senal, valor)
        salida(f'Escrito. Relectura: {senal} = {cliente.leer_senal(senal)}')
        return 0
    except rws_io.ErrorRws as exc:
        salida(f'ERROR: {exc}')
        return 1


if __name__ == '__main__':
    sys.exit(main())
