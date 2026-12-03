# Archivos MATLAB auxiliares de desarrollo

Durante el desarrollo de nuestro sistema de control utilizamos archivos `.m` para implementar y revisar los algoritmos que posteriormente incorporamos en los bloques MATLAB Function de los modelos Simulink. Conservamos estas copias como referencia de desarrollo, separadas de los archivos de ejecución definitiva. No modificamos su contenido y mantenemos la carpeta de procedencia de cada archivo.

## Contenido

| Archivo | Implementación de referencia en los modelos SLX |
|---|---|
| `Actuadores_Pala.m` | Bloque de accionamientos |
| `Modelo_Terreno_Pala.m` | Bloque de terreno y carga útil |
| `Parametros_Integralp3.m` | Parámetros almacenados en el Model Workspace |
| `Potencia_aplicada.m` | Bloque de potencia y energía |
| `Preparar_Msg_ROS2.m` | Bloque de preparación de mensajes |
| `dinamica_virtual.m` | Bloque de dinámica virtual |
| `evaluador_dinamico.m` | Bloque de evaluación dinámica |
| `generador_trayectorias.m` | Bloque de generación de trayectorias |
| `ley_control.m` | Bloque de la ley de control |

Conservamos 9 archivos de `integral`, 8 de `no_integral`, 9 de `ablacion_ki0` y 9 de `robustez`. La carpeta `no_integral` no contenía una copia externa de `Actuadores_Pala.m`.

## Reproducción de los experimentos

Utilizamos los modelos `.slx` de [`03_Control`](../03_Control) como referencia definitiva. Algunas copias de esta carpeta corresponden a etapas anteriores: por ejemplo, el generador externo no incluye la flexibilización de tolerancias presente en los modelos publicados y la copia externa del modelo de terreno no incluye la separación nominal/real mediante `gamma_F` del modelo de robustez. El script de parámetros contiene ganancias integrales que no representan todas las configuraciones estudiadas.

Mantenemos en cada carpeta de ejecución `Matriz_M3.m`, `Matriz_C3.m` y `Vector_G3.m`, utilizadas por el bloque interno `evaluador_dinamico`, junto con `+bus_conv_fcns` y los registros de simulación. Para reproducir los resultados, abrimos el modelo desde la carpeta del experimento siguiendo el [README principal](../README.md). No agregamos esta carpeta de auxiliares al path de MATLAB ni reemplazamos los bloques internos con estas copias.

Estos archivos auxiliares no constituyen un modelo histórico completo de las pruebas preliminares de robustez. Conservamos los registros de dichas pruebas y su explicación por separado en [`pruebas_preliminares`](../03_Control/robustez/pruebas_preliminares/README.md).
