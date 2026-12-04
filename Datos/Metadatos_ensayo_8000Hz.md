# Registro histórico de 8000 Hz

El archivo **ensayo_kd_fijo_20261120_235058.csv** se guardó el 20 de noviembre de 2026 a las 23:50:58, hora de Costa Rica. Registra 137 muestras en pasos de 20 ms, de 0 a 2720 ms. El tiempo se refiere al armado del control y el archivo no marca la liberación del cubo.

## Mensajes recuperados del puerto serie

~~~text
# S3_PID_PFM_CONFIRMACION: BOOT o g para cero+control.
# PARADA,ANGULO35,theta_cd=3567,omega_cdps=23960
# ENSAYO_GUARDADO_VERIFICADO,id=1622741205,n=137,bytes=1664,libres=201
# ULTIMO_ENSAYO,id=1622741205,n=137,fin_ms=2720,motivo=ANGULO35
# GANANCIAS_ENSAYO,kp=350.0,kd=50.0,ki=400.0,integralMax=1500.0
~~~

El identificador de arranque y las ganancias vinculan el registro con la versión **Cubli_S3_PID_PFM_Confirmacion**. Se incluye este registro para reproducir el modelo empírico. El firmware de la entrega corresponde a la configuración de 5000 Hz. No se encontró una copia del firmware asociada al ID del ensayo que permita comprobar la revisión exacta que se cargó.

La primera orden de 8000 Hz aparece a los 2520 ms. La protección interviene 200 ms después, en 35,67° y 239,6°/s. PFM es la frecuencia ordenada y no mide el par ni la velocidad de la rueda.
