# Balancín de dos ruedas

Proyecto final de Control y Sistemas (Facultad de Ingeniería, UNCuyo, 2026).
Modelado, estimación de estado y control discreto de un péndulo invertido sobre dos
ruedas, construido con un ESP32-C3 SuperMini, una IMU MPU-6050, un puente H DRV8833
y dos motores N20 con encoder y caja 1:20.

El control final es una cascada: un lazo externo de balance (LQR o PD) calcula la
velocidad de rueda de referencia y un PI por motor la sigue; un observador estima el
estado con el encoder y el giróscopo, y un PI de rumbo corrige el giro. El robot
avanza y gira por comandos enviados por Bluetooth (BLE).

- Video de los ensayos: https://youtu.be/mo14gluk-cE
- CAD completo del robot (Onshape): https://cad.onshape.com/documents/bee945e658dabf66a21c0542/w/9df9cc928e81ffcc2a795e7b/e/c72d502f1ea560802eeee798
- Informe: [`Informe/main.pdf`](Informe/main.pdf)

## Contenido

| Carpeta | Contenido |
|---|---|
| `Informe/` | Informe en LaTeX (`main.tex`, `sections/`, `referencias.bib`) y el PDF compilado. |
| `Imagenes/` | Diagramas de cuerpo libre y figuras (Ipe y PDF); `generadores/` crea los diagramas. |
| `firmware/balancin/` | Firmware del robot (Arduino, ESP32-C3): control cada 5 ms en una tarea de FreeRTOS y comandos por BLE. `balance_F3_param.h` contiene las ganancias exportadas desde MATLAB. |
| `firmware/pruebas_pc/` | Pruebas en la PC de la lógica del firmware (perfiles de movimiento, PD, rumbo). |
| `PCB/Balancin_PCB/` | Placa en KiCad (esquemático, PCB y STEP). |
| `simulacion/` | `variables.m` (único origen de los parámetros), modelos de Simulink (`modelos/`), scripts de identificación, diseño, simulación y validación (`scripts/`) y datos de los ensayos (`datos/`). |
| `scripts_python/` | Envío de comandos y registro de telemetría por BLE. |

## Uso

Simulación (MATLAB R2023b con Simulink y Control System Toolbox), desde `simulacion/`:

```matlab
run('scripts/preparar_modelo.m')   % carga las variables de variables.m
open_system('modelos/balancin.slx')
```

Los modelos se arman en bloques elementales desde `scripts/desagregar_lib.m`, que
genera `modelos/lib_balancin.slx`. Los ensayos del robot se comparan con la
simulación con `scripts/validacion/validar_F4.m`.

Firmware: abrir `firmware/balancin/balancin.ino` en el IDE de Arduino con el paquete
`esp32` y la placa "Nologo ESP32C3 Super Mini". Después de cargarlo, apagar y
encender el robot para reiniciar la IMU.

Comandos por BLE desde la PC (Python 3 con `bleak`):

```
python scripts_python/ble_cmd.py "balancear 1"   # LQR + PI
python scripts_python/ble_cmd.py "irx 0.3"       # avanzar 0,3 m
python scripts_python/ble_cmd.py "girar 180"     # girar 180°
```

Grabación de un ensayo a CSV: `scripts_python/grabar_balance.py`.

Informe, desde `Informe/`: `pdflatex main`, `biber main`, `pdflatex main`, `pdflatex main`.

## Datos

Cada ensayo se guarda en un CSV nuevo, sin modificar, en `simulacion/datos/<código>/`;
los resultados procesados están en `procesado/`. El listado de los ensayos del robot
con el control final está en `simulacion/datos/F4/F4_ensayos.csv`.

## Autor

Francisco Miranda.
