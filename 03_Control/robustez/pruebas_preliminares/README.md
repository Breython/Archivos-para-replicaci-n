# Pruebas preliminares de robustez

Estos registros se conservan para documentar el desarrollo del sistema y no se utilizan para reproducir la comparación nominal/+10 % del artículo.

| Archivo | Resistencia adicional | Resultado registrado |
|---|---:|---|
| `out1robustez10.mat` | +10 % | Ciclo incompleto; carga residual aproximada de 49,63 t; sin saturación registrada. |
| `out1robustez20.mat` | +20 % | Ciclo incompleto; carga residual aproximada de 52,88 t; con saturación registrada. |

Según el historial de desarrollo descrito por los autores, estas ejecuciones corresponden a pruebas anteriores a la incorporación de la lógica de flexibilización de las tolerancias de llegada. Bajo perturbación, las desviaciones de posición y velocidad podían impedir el asentamiento requerido para avanzar entre fases y completar la descarga. En la configuración publicada, el generador admite tolerancias secundarias tras 8 s de espera. El bloque de terreno conserva sus propias condiciones de llegada para iniciar la descarga.

La separación responde a la diferencia de configuración y no a que los resultados sean desfavorables. La versión exacta del modelo que produjo cada registro preliminar y sus parámetros históricos no están identificados en el material actualmente publicado; si se recuperan, deben archivarse junto con estos registros. El commit anterior a esta reorganización es [`99ea2b5`](https://github.com/Breython/Archivos-para-replicaci-n/tree/99ea2b5963ebc65809be29a43e85d27f622c326a/03_Control/robustez).

Los registros definitivos son [`robusto0.mat`](../robusto0.mat) y [`out1robusto10.mat`](../out1robusto10.mat), y el modelo de referencia es [`backes_int_robustez.slx`](../backes_int_robustez.slx). Para reproducir la comparación se debe mantener la misma configuración de trayectorias, ganancias y condiciones iniciales, variando únicamente `gamma_F` de 1,00 a 1,10. La finalización se verifica mediante los ciclos y descargas completados y la carga residual.

El resultado preliminar de +20 % no demuestra el comportamiento de la versión definitiva a ese nivel de perturbación. No se afirma que la configuración definitiva supere una perturbación del 20 %. Tampoco se deduce estabilidad robusta general de la prueba del 10 %.
