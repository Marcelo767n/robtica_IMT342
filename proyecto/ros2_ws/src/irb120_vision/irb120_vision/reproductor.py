"""Ráfagas finitas de imágenes por ID. Cada cuadro se emite una vez."""
from irb120_vision.perfil import leer_imagen


class Reproductor:
    def __init__(self, captura, base):
        secuencias = captura.get('secuencias')
        if not isinstance(secuencias, dict) or not secuencias:
            raise ValueError('captura.secuencias debe contener ráfagas por ID')
        self.secuencias = {}
        for ident, rutas in secuencias.items():
            if type(ident) is not int or ident <= 0 or not isinstance(rutas, list) or not rutas:
                raise ValueError('cada ráfaga requiere un ID entero positivo y una lista de imágenes')
            self.secuencias[ident] = tuple(leer_imagen(base, ruta) for ruta in rutas)
        self.ciclico = captura.get('repetir_secuencias', False)
        if type(self.ciclico) is not bool:
            raise ValueError('captura.repetir_secuencias debe ser booleano')
        if self.ciclico and sorted(self.secuencias) != list(range(1, len(self.secuencias) + 1)):
            raise ValueError('para repetir secuencias, los ID deben comenzar en 1 y ser consecutivos')
        self.clave = None
        self.cuadros = iter(())

    def solicitar(self, ident, sesion):
        clave = (sesion, ident)
        if clave == self.clave:
            return
        self.clave = clave
        indice = (ident - 1) % len(self.secuencias) + 1 if self.ciclico else ident
        self.cuadros = iter(self.secuencias.get(indice, ()))

    def cancelar(self):
        self.cuadros = iter(())

    def siguiente(self):
        return next(self.cuadros, None)
