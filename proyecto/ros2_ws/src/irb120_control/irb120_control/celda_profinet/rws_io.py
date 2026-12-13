"""Cliente de E/S por RWS para IRC5 con RobotWare 6 (RWS 1.0). Sin ROS; la sesión HTTP se inyecta.

Lee todas las señales de un dispositivo en UNA petición (con respaldo señal a señal) y escribe un DO con
`POST …?action=set`. Si no se dan red ni dispositivo (None) las señales se piden por `/rw/iosystem/signals/{nombre}`.
Los tiempos de espera son cortos: una lectura lenta cuenta como enlace perdido."""
import getpass

RED, DISPOSITIVO = 'PROFINET', 'PN_Internal_Device'
TIMEOUT_S = .5


class ErrorRws(Exception):
    """Fallo de la E/S por RWS, con mensaje en español."""


class ErrorPermiso(ErrorRws):
    """HTTP 403: falta Access Level «All» en el DO o permiso de escritura de E/S del usuario RWS."""


def abrir_sesion(usuario='Default User'):
    """Sesión requests con autenticación Digest. Pide la contraseña en la terminal; no se guarda."""
    import requests
    from requests.auth import HTTPDigestAuth
    sesion = requests.Session()
    sesion.trust_env = False
    sesion.auth = HTTPDigestAuth(usuario, getpass.getpass(f'Contraseña RWS de "{usuario}" (no se guarda): '))
    return sesion


def _numero(valor):
    try:
        return 1 if float(valor) != 0 else 0
    except (TypeError, ValueError):
        return None


def _nombre(item):
    """Nombre de la señal de un elemento de la lista RWS: `name` o el último tramo de `_title`."""
    nombre = item.get('name')
    if not nombre and isinstance(item.get('_title'), str):
        nombre = item['_title'].rstrip('/').split('/')[-1]
    return nombre if isinstance(nombre, str) and nombre else None


def _elementos(datos):
    """Lista de elementos de una respuesta RWS 1.0 (`_embedded._state`, o `state`), tolerante a la forma."""
    if not isinstance(datos, dict):
        return []
    for ruta in (('_embedded', '_state'), ('state',), ('_embedded', 'resources')):
        actual = datos
        for clave in ruta:
            actual = actual.get(clave) if isinstance(actual, dict) else None
        if isinstance(actual, list):
            return actual
    return []


def parsear_senales(datos):
    """{nombre: 0/1} desde la respuesta JSON de la lista (o de una sola señal). Lo ilegible se omite."""
    salida = {}
    for item in _elementos(datos):
        if not isinstance(item, dict):
            continue
        nombre, valor = _nombre(item), _numero(item.get('lvalue'))
        if nombre is not None and valor is not None:
            salida[nombre] = valor
    return salida


class RwsIo:
    def __init__(self, sesion, base, red=RED, dispositivo=DISPOSITIVO, timeout=TIMEOUT_S):
        self.sesion, self.base, self.red, self.dispositivo, self.timeout = sesion, base.rstrip('/'), red, dispositivo, timeout

    # ---------- rutas ----------
    def _ruta_senal(self, nombre):
        if self.red and self.dispositivo:
            return f'{self.base}/rw/iosystem/signals/{self.red}/{self.dispositivo}/{nombre}'
        return f'{self.base}/rw/iosystem/signals/{nombre}'

    def _pedir(self, metodo, url, **kw):
        try:
            resp = getattr(self.sesion, metodo)(url, timeout=self.timeout, allow_redirects=False, **kw)
        except Exception as exc:   # requests.RequestException, sin importar requests aquí
            raise ErrorRws(f'RWS sin respuesta ({type(exc).__name__}: {exc})') from exc
        if resp.status_code == 403:
            raise ErrorPermiso(
                'RWS respondió 403 (prohibido). Para escribir un DO el usuario RWS necesita el permiso de '
                'escritura de E/S (Grant en el FlexPendant/UAS) y la señal debe tener Access Level «All» en '
                'la configuración EIO (docs/celda_profinet/IRC5_PROFINET.md).')
        if resp.status_code == 401:
            raise ErrorRws('RWS respondió 401: usuario o contraseña incorrectos.')
        if resp.status_code not in (200, 201, 202, 204):
            raise ErrorRws(f'RWS respondió HTTP {resp.status_code} en {url.replace(self.base, "")}.')
        return resp

    @staticmethod
    def _json(resp):
        try:
            return resp.json()
        except ValueError as exc:
            raise ErrorRws('RWS devolvió una respuesta que no es JSON.') from exc

    # ---------- lectura ----------
    def leer_senal(self, nombre):
        valores = parsear_senales(self._json(self._pedir('get', self._ruta_senal(nombre), params={'json': '1'})))
        if nombre not in valores:
            raise ErrorRws(f'La señal «{nombre}» no está en la respuesta de RWS.')
        return valores[nombre]

    def detalle_senal(self, nombre):
        """SOLO LECTURA. Campos crudos de la señal: lvalue (lógico), pvalue (físico), lstate/phstate (p. ej. «simulated»,
        «valid»). 12/12: DO0–DO15 se leían en 1 tras escribirlas, pero eso es el valor LÓGICO; sin pvalue/phstate no se
        sabe si la tarjeta d652 sacó voltaje (unidad caída, sin 24 V, simulada)."""
        datos = self._json(self._pedir('get', self._ruta_senal(nombre), params={'json': '1'}))
        for item in _elementos(datos):
            if isinstance(item, dict) and _nombre(item) == nombre:
                return {k: item.get(k) for k in ('lvalue', 'pvalue', 'lstate', 'phstate', 'type', 'category')}
        raise ErrorRws(f'La señal «{nombre}» no está en la respuesta de RWS.')

    def detalle_dispositivo(self):
        """SOLO LECTURA. Estado de la unidad de E/S (p. ej. DeviceNet/d652): lstate/pstate («running», «not running»…)."""
        if not (self.red and self.dispositivo):
            raise ErrorRws('Falta --red y --dispositivo para leer el estado de la unidad.')
        url = f'{self.base}/rw/iosystem/devices/{self.red}/{self.dispositivo}'
        datos = self._json(self._pedir('get', url, params={'json': '1'}))
        for item in _elementos(datos):
            if isinstance(item, dict):
                return {k: v for k, v in item.items() if not k.startswith('_')}
        return {}

    def leer_todas(self, nombres=None):
        """{nombre: 0/1} del dispositivo: una petición; si falta alguna de `nombres`, lee esas una a una."""
        url = f'{self.base}/rw/iosystem/signals'
        try:
            valores = parsear_senales(self._json(self._pedir(
                'get', url, params={'network': self.red, 'device': self.dispositivo, 'json': '1'})))
        except ErrorPermiso:
            raise
        except ErrorRws:
            if not nombres:
                raise
            valores = {}
        for nombre in nombres or ():
            if nombre not in valores:
                valores[nombre] = self.leer_senal(nombre)
        return valores

    def listar(self):
        """Todas las señales del controlador, SOLO LECTURA: [{nombre, tipo, valor, red, dispositivo}] (para encontrar
        la DO de la pinza). Los campos que RWS no da quedan en None."""
        datos = self._json(self._pedir('get', f'{self.base}/rw/iosystem/signals', params={'json': '1'}))
        salida = []
        for item in _elementos(datos):
            if not isinstance(item, dict) or _nombre(item) is None:
                continue
            tramos = [t for t in str(item.get('_title') or '').strip('/').split('/') if t]
            tipo = item.get('type')
            salida.append({'nombre': _nombre(item), 'tipo': tipo if isinstance(tipo, str) else None,
                           'valor': _numero(item.get('lvalue')),
                           'red': tramos[-3] if len(tramos) >= 3 else None,
                           'dispositivo': tramos[-2] if len(tramos) >= 3 else None})
        return salida

    # ---------- escritura ----------
    def escribir(self, nombre, valor):
        self._pedir('post', self._ruta_senal(nombre), params={'action': 'set'},
                    data={'lvalue': '1' if valor else '0'})
