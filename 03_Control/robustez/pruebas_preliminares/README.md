# Pruebas preliminares de robustez

Conservamos estos registros para documentar el desarrollo de nuestro sistema de control y generación de trayectorias. No los utilizamos para reproducir la comparación nominal/+10 % presentada en el artículo.

| Archivo | Resistencia adicional | Resultado registrado |
|---|---:|---|
| `out1robustez10.mat` | +10 % | Ciclo incompleto; carga residual aproximada de 49,63 t; sin saturación registrada. |
| `out1robustez20.mat` | +20 % | Ciclo incompleto; carga residual aproximada de 52,88 t; con saturación registrada. |

Durante el desarrollo realizamos estas pruebas antes de incorporar la lógica de flexibilización de las tolerancias de llegada. Observamos que, bajo perturbación, las desviaciones de posición y velocidad podían impedir el asentamiento requerido para avanzar entre fases y completar la descarga.

Posteriormente, incorporamos al generador de trayectorias tolerancias secundarias que se habilitan después de 8 s de espera, manteniendo la comprobación de asentamiento antes de avanzar. Conservamos las condiciones de llegada del bloque de terreno para iniciar la descarga. Documentamos los valores de las tolerancias en la [sección 7.1 del README principal](../../../README.md#71-tolerancias-de-llegada-y-trazabilidad-de-las-pruebas).

Separamos estos registros de los definitivos debido a la diferencia de configuración, no por el carácter desfavorable de sus resultados. Conservamos los archivos originales sin alterar sus datos. No hemos identificado en el material actualmente publicado la versión exacta del modelo ni todos los parámetros históricos que produjeron cada registro preliminar. Si recuperamos esas versiones, las archivaremos junto con los registros. La versión del repositorio anterior a la reorganización corresponde al commit [`99ea2b5`](https://github.com/Breython/Archivos-para-replicaci-n/tree/99ea2b5963ebc65809be29a43e85d27f622c326a/03_Control/robustez).

Para la comparación definitiva utilizamos [`robusto0.mat`](../robusto0.mat) y [`out1robusto10.mat`](../out1robusto10.mat). Publicamos como modelo de referencia [`backes_int_robustez.slx`](../backes_int_robustez.slx). Para reproducir la comparación se debe mantener la misma configuración de trayectorias, ganancias y condiciones iniciales, variando únicamente `gamma_F` de 1,00 a 1,10. Verificamos la finalización mediante los ciclos y descargas completados y la carga residual.

Limitamos nuestras conclusiones a los escenarios nominal y perturbado en un 10 %. El registro preliminar del 20 % no demuestra el comportamiento de la configuración definitiva a ese nivel de perturbación. No afirmamos que dicha configuración supere una perturbación del 20 % ni que la prueba del 10 % demuestre estabilidad robusta general.
