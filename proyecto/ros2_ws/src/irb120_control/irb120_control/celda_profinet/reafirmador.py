"""Qué salidas hay que escribir al IRC5: solo lo que cambió, y todo se re-afirma cada `periodo_s`. Sin ROS ni red."""


class Reafirmador:
    def __init__(self, periodo_s=1.):
        self.periodo_s = periodo_s
        self.deseado = {}
        self.escrito = {}     # nombre → (valor, instante de la última escritura confirmada)

    def fijar(self, valores):
        for nombre, valor in valores.items():
            self.deseado[nombre] = 1 if valor else 0

    def pendientes(self, ahora):
        """[(nombre, valor)] por escribir: cambiaron o toca re-afirmarlos."""
        salida = []
        for nombre, valor in self.deseado.items():
            previo = self.escrito.get(nombre)
            if previo is None or previo[0] != valor or ahora - previo[1] >= self.periodo_s:
                salida.append((nombre, valor))
        return salida

    def confirmar(self, nombre, valor, ahora):
        self.escrito[nombre] = (valor, ahora)

    def olvidar(self):
        """Tras perder el enlace: al volver se escribe todo otra vez."""
        self.escrito.clear()
