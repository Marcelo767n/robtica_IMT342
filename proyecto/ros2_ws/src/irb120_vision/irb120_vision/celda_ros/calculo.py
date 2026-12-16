"""Los cálculos largos del ciclo (IK, zonas prohibidas, trayectoria) en un proceso aparte: en el mismo proceso dejaban sin atender los tópicos
1–3 s y el enlace con el PLC parecía caerse (ensayo del 16/12 02:30). Las funciones son las de ciclo_demo, sin cambios."""
import multiprocessing as mp
from concurrent.futures import ProcessPoolExecutor

from irb120_vision import ciclo_demo

FUNCIONES = ('generar', '_agarre_desde', '_zonas', '_varilla', 'preparar_rapido', 'plan_apartar', '_baile', '_elegir_profundidad')


def _llamar(nombre, args):
    return getattr(ciclo_demo, nombre)(*args)


def _listo():
    from irb120_vision import proponer_retiro, seguridad_pinza  # noqa: F401  (deja cargado lo pesado)
    return True


def aparte():
    """Desde aquí ciclo_demo calcula en el proceso auxiliar. → el ejecutor (cerrarlo al terminar)."""
    ej = ProcessPoolExecutor(1, mp_context=mp.get_context('spawn'))
    ej.submit(_listo).result()
    for n in FUNCIONES:
        setattr(ciclo_demo, n, lambda *a, _n=n: ej.submit(_llamar, _n, a).result())
    return ej
