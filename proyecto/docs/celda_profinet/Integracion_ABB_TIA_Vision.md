| Red | Condición y acción |
|---|---|
| 1. Permisos | Con emergencia inactiva, comunicación válida, RB_Listo, cintas detenidas, cilindros retraídos y caja en la entrada, aceptar un nuevo pulso de marcha |
| 2. Posicionamiento | MB lleva la caja por P4, P5 y P6. P6 inicia T_Lectura. Al vencer, detener MB frente a CW |
| 3. Solicitud | Con la caja detenida y los resultados anteriores borrados, activar PLC_CajaEnLectura e iniciar TON T_Robot de 15 s |
| 4. Recepción | Mientras se espera, cero resultados significa esperar. Si hay exactamente uno, memorizarlo antes de cambiar los bits. Dos o tres simultáneos producen falla. Si vence T_Robot sin respuesta, detener el ciclo y avisar al HMI |
| 5. Confirmación | Activar PLC_ResultadoRecibido y quitar PLC_CajaEnLectura. ABB borra los tres resultados. Cuando estén en cero, quitar PLC_ResultadoRecibido y seleccionar la rama con el valor memorizado |
| 6. Ejecución | Aplicar la ruta de la sección 5. Enclavar CW con RB_FueraDeZona y comunicación válida durante toda la orden |
| 7. Final y fallas | Contar cada operación una vez, limpiar el estado de ciclo cuando corresponda y exigir nueva marcha en modo normal. Priorizar emergencia y pérdida de comunicación en todas las etapas |

### Ejemplo de intercambio para una caja negra

| Instante | CajaEnLectura | ResNegro | ResultadoRecibido | Memoria PLC |
|---|---:|---:|---:|---|
| Reposo | 0 | 0 | 0 | Vacía |
| Caja detenida | 1 | 0 | 0 | Vacía |
| Visión responde | 1 | 1 | 0 | Pendiente |
| PLC guarda el resultado | 0 | 1 | 1 | Negra |
| ABB borra la respuesta | 0 | 0 | 1 | Negra |
| PLC termina el intercambio | 0 | 0 | 0 | Negra |

Mantener las señales hasta su confirmación evita perder pulsos entre los tiempos de scan del PLC, ABB y ROS. El reconocimiento de lectura no equivale a retiro terminado.

## 5. Qué hacer con cada resultado

- **Negra en normal:** el ABB memoriza también la decisión y ejecuta una sola recogida después de la confirmación. Mantener la mesa detenida. Aproximar con pinza abierta, descender, cerrar, verificar sujeción, levantar, trasladar, apoyar, abrir y retirar el brazo. El PLC espera RB_RetiroCompleto de esta caja y RB_FueraDeZona antes de finalizar. Propuesta de rearme: mantener RetiroCompleto hasta la siguiente solicitud, borrarlo al recibirla y exigir que el PLC haya visto el cero antes de aceptar un nuevo uno.
- **Blanca:** esperar fuera de zona, extender y retraer CW. Arrancar MC y MA juntas. Al pasar P3, CZ queda inactivo. En P2 detener MC. En P1 iniciar T_Fin y después detener MA. En normal esperar retiro manual y nueva marcha.
- **No segura:** esperar fuera de zona y accionar CW. MC lleva la caja hasta P3. Tras T_CZ, detener MC y usar CZ para devolverla a la cinta 2. MB pasa por P5 y P6. Repetir posicionamiento y pedir una imagen nueva.
- **Cíclico:** inhibir el retiro robótico. En la ruta de salida, CX devuelve la caja a la entrada de MB al terminar T_Fin. Si se desactiva el modo, completar el recorrido y detenerse en el punto de retiro. El PDF no especifica expresamente la ruta de una negra en cíclico. Propuesta pendiente de aprobación: dirigirla por la ruta blanca hasta CX conservando el color real. Evitar que Ladder espere RetiroCompleto cuando el retiro está inhibido.

### Temporizadores y HMI

Valores iniciales de la guía, ajustables en banco. T_Lectura, T_CZ y T_Fin se calibran en la mesa. Empuje de CW, CZ y CX de 1,5 s, retorno de 1 s, vigilancia de cada cinta de 10 s y respuesta de visión de 15 s. Los cilindros de mesa usan tiempos por falta de finales de carrera conectados. Definir vigilancia independiente para el retiro y el borrado de respuesta. Los 15 s de lectura no son el tiempo de movimiento del brazo.

Mostrar en HMI etapa, última lectura, sensores, motores, válvulas, modo, contadores y alarmas. Separar los contadores de clasificación y recirculación para no sumar una misma transición en cada scan.

## 6. Integración del código de visión con ROS 2 Jazzy

Propuesta de software para adaptar el código existente. Los nombres siguientes aún no se han comprobado en el workspace.

| Componente | Responsabilidad |
|---|---|
| nodo_abb_io | Leer las solicitudes del IRC5 y entregar al programa ABB el resultado mediante una interfaz acordada. Verificar permisos y servicios disponibles |
| nodo_coordinador | Detectar una solicitud nueva, asignar identificador de lectura, congelar el resultado válido y esperar confirmación |
| nodo_vision | Capturar una imagen posterior a la solicitud y devolver NEGRO, BLANCO o NO_SEGURO con el mismo identificador |
| nodo_robot | Coordinar con el ejecutor de movimientos existente y confirmar fin de trayectoria |
| nodo_pinza | Solicitar apertura o cierre al único responsable de DO7 y distinguir orden eléctrica de agarre físico |

Si la visión ya corre en Python, encapsular su función de clasificación sin reescribir el algoritmo. Una interfaz posible es un servicio ROS 2 de solicitud y respuesta. Si se usan tópicos, incluir el identificador en ambos mensajes para descartar respuestas viejas. El identificador puede quedarse dentro de ROS.

```text
Al recibir una solicitud nueva y válida
    capturar una imagen nueva
    descartar resultados de otra solicitud
    publicar exactamente un bit de clasificación
    mantenerlo hasta que el PLC confirme
    borrar los tres bits y esperar que el PLC retire la confirmación
    si la decisión guardada es negra y el modo permite retiro
        entregar una única orden al ejecutor del robot
    esperar una nueva solicitud
```

Una cámara caída o una respuesta vencida es una falla de comunicación o adquisición. Reservar NO_SEGURO para imágenes válidas que el algoritmo no pueda clasificar. Acordar el umbral con quienes desarrollaron la visión. Evitar que una lectura tardía vuelva a iniciar un ciclo tras una falla.

## 7. Pruebas de aceptación

Primero usar un DB simulado y salidas físicas inhibidas. Separar las variables de prueba de la periferia real. Después probar el enlace sin movimiento y finalmente la celda con el docente presente.

| Prueba | Resultado esperado |
|---|---|
| Solicitud mantenida varios scans | Una clasificación y una confirmación |
| Negra en normal | Un retiro. La mesa espera fin nuevo y zona libre |
| Blanca | CW espera al brazo, MC y MA coordinadas, CZ inactivo |
| Incierta seguida de blanca | Una recirculación y una lectura nueva |
| Dos colores simultáneos o respuesta antigua | No ejecutar una ruta incorrecta |
| Cámara sin responder | Falla al vencer T_Robot |
| RB_Listo cae o PROFINET se pierde | Inhibir arranque o detener mesa, avisar al HMI y evitar rearranque automático |
| Brazo en zona | CW permanece inhibido |
| Modo cíclico y salida de modo | Sin retiro robótico. Finalizar recorrido en curso al desactivar |
| Pinza sin caja y luego con carga controlada | Verificar sentido, sujeción y liberación antes del ciclo completo |

**Seguridad:** PLC_Emergencia y RB_FueraDeZona son señales ordinarias de coordinación. La protección de personas requiere el circuito de seguridad validado. La guía exige detener motores, desenergizar electroválvulas, notificar al ABB y volver a reposo en emergencia. Una válvula monoestable podría soltar la carga al perder energía. Resolver ese riesgo con el docente antes de levantar cajas. Tras una falla, asegurar la zona, corregir la causa, reconocer la alarma y exigir marcha deliberada.

## 8. Pendientes para cerrar la integración

- [ ] Registrar opción PROFINET, puerto, GSDML, nombre de estación, IP y direcciones definitivas.
- [ ] Revisar el Ladder real y vincular las etapas a los diez tags de intercambio.
- [ ] Acordar interfaz visión–ABB, criterios de clasificación y responsable único de DO7.
- [ ] Validar la rama negra en cíclico, rearme del retiro y gestión de fallas.
- [ ] Registrar pruebas de red, pinza y ciclo completo. Guardar versiones del PLC, ABB y ROS que funcionen juntas.

Prueba del Piloto


Guarda este script como prueba_piloto_do7.py. Envía un solo pulso de 1 segundo. Te pide las credenciales localmente, comprueba que DO7 está inicialmente apagada y no reintenta el POST si ocurre un error.

#!/usr/bin/env python3
import getpass
import sys
import time

import requests
from requests.auth import HTTPDigestAuth

BASE = "http://192.168.125.1"
SIGNAL = "/rw/iosystem/signals/DeviceNet/d652/DO7"
TIMEOUT = 5


def leer_estado(session):
    response = session.get(
        f"{BASE}{SIGNAL}?json=1",
        timeout=TIMEOUT,
    )
    response.raise_for_status()
    return response.json()["_embedded"]["_state"][0]


def main():
    usuario = input("Usuario UAS del IRC5: ").strip()
    contrasena = getpass.getpass("Contraseña UAS: ")

    with requests.Session() as session:
        session.auth = HTTPDigestAuth(usuario, contrasena)
        session.headers.update({"Accept": "application/json"})

        estado = leer_estado(session)
        print(
            f"Antes: lvalue={estado['lvalue']}, "
            f"pvalue={estado['pvalue']}, phstate={estado['phstate']}"
        )

        if estado["phstate"] != "valid":
            sys.exit("Estado físico no válido; no se envió el pulso.")
        if estado["lstate"] == "simulated":
            sys.exit("La señal está simulada; no se envió el pulso.")
        if str(estado["lvalue"]) != "0" or str(estado["pvalue"]) != "0":
            sys.exit("DO7 no está apagada; no se envió el pulso.")

        confirmar = input("Enviar un pulso de 1 segundo a DO7? Escribe SI: ")
        if confirmar != "SI":
            sys.exit("Prueba cancelada.")

        try:
            response = session.post(
                f"{BASE}{SIGNAL}?action=set",
                data={
                    "lvalue": "1",
                    "mode": "pulse",
                    "Pulses": "1",
                    "ActivePulse": "1000",
                    "PassivePulse": "1000",
                    "userlog": "true",
                },
                timeout=TIMEOUT,
            )
        except requests.RequestException as exc:
            sys.exit(
                f"Error al enviar la orden: {exc}\n"
                "No se reintentó automáticamente; revisa DO7 antes de otra prueba."
            )

        if response.status_code != 204:
            sys.exit(
                f"RWS respondió HTTP {response.status_code}: {response.text}\n"
                "No se reintentó automáticamente."
            )

        print("RWS aceptó el pulso (HTTP 204). Observa el piloto.")

        fin = time.monotonic() + 5
        while time.monotonic() < fin:
            time.sleep(0.25)
            try:
                estado = leer_estado(session)
            except requests.RequestException as exc:
                sys.exit(
                    f"El pulso fue aceptado, pero falló la lectura posterior: {exc}"
                )
            if str(estado["lvalue"]) == "0" and str(estado["pvalue"]) == "0":
                print("DO7 volvió a 0.")
                return

        print("DO7 no confirmó el retorno a 0 en 5 segundos; revisa el estado.")


if __name__ == "__main__":
    main()

Instala requests si hace falta con python3 -m pip install requests y ejecútalo con python3 prueba_piloto_do7.py. La solicitud de pulso sigue la operación pulse documentada por ABB RWS.

El piloto confirma que el punto de prueba se energizó. Por sí solo, no verifica el consumo ni el funcionamiento de la electroválvula conectada.

## Referencias

- Proyecto_Final_Clasificacion_Cajas.pdf, apartados 4 a 8. Secuencia, señales, temporizadores, HMI y seguridad.
- [ABB IRC5 Compact, conectores exteriores, pp. 88–89](https://library.e.abb.com/public/82a5cf88808c4e8abafd194f57eb966b/3HAC047138%20PM%20IRC5%20Compact-es.pdf#page=88)
- [ABB DeviceNet, DSQC 652, pp. 87–92](https://library.e.abb.com/public/caebdf46dc244fcebca8df32434d8185/3HAC050992%20AM%20DeviceNet%20Master%20Slave%20RW%206-en.pdf#page=87)
- [ABB PROFINET Controller/Device, RobotWare 6](https://library.e.abb.com/public/773f04b89d1c40efb476593b16678700/3HAC065546%20AM%20PROFINET%20Controller%20Device%20RW%206-en.pdf)
- [Festo Didactic 567199](https://ip.festo-didactic.com/Infoportal/TP/Components/Part567199/Documentation/DataSheet.pdf) y [catálogo VUVG, pp. 41, 43 y 113](https://www.festo.com/media/catalog/205295_documentation.pdf)
