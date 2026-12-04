# Cubo autoequilibrado de un eje

Proyecto Final Fase 2 del Laboratorio de Control Automático, Grupo 50, Instituto Tecnológico de Costa Rica. Integrantes: Alejandro Arce, Mauro Navarro y Gabriel Alfaro.

El prototipo usa una rueda de reacción accionada por un motor Nidec para corregir la inclinación del cubo sobre una arista. La ESP32-S3 obtiene la inclinación y la velocidad angular del MPU6050. El botón BOOT fija la posición de referencia del montaje.

## Objetivos de control

Se planteó regular la inclinación en torno a 0°. La prueba de referencia parte de 5° y busca entrar en la banda de ±0,1° en un máximo de 4 s, limitar la excursión al lado opuesto a 0,5° y mantener el error final dentro de ±0,1°.

## Controlador y resultados

El firmware de la ESP32-S3 implementa un PID discreto con Kp = 350, Ki = 400, Kd = 50 y un ciclo nominal de 5 ms. La orden al actuador usa PFM, cambia de sentido mediante DIR y se limita a 5000 Hz. Ante una inversión el programa aplica el freno al menos 20 ms. El corte angular se activa al superar 35° en magnitud.

El equipo observó entre 3 y 4 s de balance transitorio. En el ensayo registrado con el firmware final, la orden alcanzó −5000 Hz y el cubo terminó por corte a −35,61°. La duración libre se estimó por observación y el CSV carece de una marca del instante de liberación.

En MATLAB se estimaron cinco estructuras con el registro histórico de 8000 Hz. La función de transferencia de segundo orden alcanzó un ajuste de 43,87 % y RMSE de 0,831° en un tramo reservado del mismo ensayo. El LQR teórico limitado a ±0,5 N·m se estabilizó en torno a 0,297 s y llegó a una excursión de −0,878°. La comparación con y sin control se realizó en simulación.

## Archivos

| Ruta | Contenido |
| --- | --- |
| [Informe_Fase_II.pdf](Informe_Fase_II.pdf) | Informe final, fragmentos del firmware y láminas anexas |
| [Firmware/](Firmware/) | Sketch de Arduino que se utilizó en el prototipo |
| [Datos/](Datos/) | CSV de los ensayos de 5000 y 8000 Hz y metadatos del registro histórico |
| [MATLAB/](MATLAB/) | Identificación, modelo empírico, simulaciones y resultados guardados |
| [Simulink/](Simulink/) | Modelo de un eje en lazo abierto, LQR ideal y LQR con par limitado |
| [CAD/](CAD/) y [Planos/](Planos/) | Sólidos de las piezas, rueda de reacción y planos del conjunto |
| [Figuras/](Figuras/) e [Informe_LaTeX/](Informe_LaTeX/) | Evidencia del montaje, gráficas y fuente del informe |
| [Fichas_tecnicas/](Fichas_tecnicas/) | Documentación de los componentes y fuentes consultables |

## Reproducción

- **MATLAB R2026a.** Abra la carpeta MATLAB y ejecute reproducir_fase2([], false) para regenerar los CSV y el MAT. Requiere Control System Toolbox y System Identification Toolbox. Las gráficas exportadas están en Figuras.
- **Simulink R2026a.** Abra Simulink/Fase1.slx y ejecute la simulación. Los parámetros están incorporados al modelo.
- **Firmware.** Abra el sketch control_cubo_esp32.ino en Arduino IDE y seleccione ESP32S3 Dev Module.

## Video de demostración

El enlace de YouTube se agregará después de publicar el video.

## Referencias

La geometría de referencia del Cubli se basa en el trabajo de [ReM-RC](https://github.com/remrc/Self-Balancing-Cube), con los archivos de referencia del autor en [Thingiverse](https://www.thingiverse.com/thing:6695891). El montaje documentado se adaptó para operar con una rueda de reacción.

