# Reproducción de los resultados numéricos

En esta carpeta reunimos el posprocesamiento de las ejecuciones de referencia de nuestro artículo sobre la pala eléctrica minera. Utilizamos un único programa MATLAB, `Reproducir_Resultados.m`, que lee los registros existentes sin volver a ejecutar la cosimulación, sin cambiar las ganancias y sin modificar los modelos SLX ni los archivos MAT originales.

## Requisitos y ejecución

Utilizamos el entorno de referencia del README principal (MATLAB/Simulink R2026a Update 5). Se requiere Simulink para cargar los objetos `SimulationOutput` y `Dataset`. No es necesario iniciar ROS 2 ni Gazebo para este análisis. Para regenerar simbólicamente las matrices, utilizamos por separado `02_Modelado/Generar_Dinamica_Pala3.m` (requiere Symbolic Math Toolbox); el posprocesamiento utiliza las matrices ya generadas.

Desde la raíz del repositorio, en MATLAB:

```matlab
addpath(fullfile(pwd,'05_Posprocesamiento'));
Reproducir_Resultados('todo');
```

También podemos ejecutar cada análisis por separado:

```matlab
Reproducir_Resultados('individual');
Reproducir_Resultados('comparacion');
Reproducir_Resultados('ablacion');
Reproducir_Resultados('robustez');
Reproducir_Resultados('energia');
Reproducir_Resultados('esfuerzos');
Reproducir_Resultados('dinamica');
```

Las rutas se determinan a partir de la ubicación del propio archivo. Evitamos agregar simultáneamente las carpetas de todos los controladores y las funciones auxiliares de desarrollo al path. Para la comprobación de esfuerzos, abrimos el modelo nominal de robustez solamente para consultar los parámetros almacenados en su Model Workspace; no se guarda ni ejecuta el modelo.

## Registros de entrada

| Identificación | Ruta relativa a la raíz |
|---|---|
| Backstepping integral | `03_Control/integral/out1.mat` |
| Backstepping no integral reajustado | `03_Control/no_integral/out1.mat` |
| Ablación de la acción integral | `03_Control/ablacion_ki0/out1_ki0.mat` |
| Robustez nominal | `03_Control/robustez/robusto0.mat` |
| Robustez con resistencia adicional del 10 % | `03_Control/robustez/out1robusto10.mat` |
| Registro de la validación energética adicional | `05_Posprocesamiento/datos_validacion/Registro_Validacion_Energetica.mat` |
| Referencia procesada de la validación energética | `05_Posprocesamiento/datos_validacion/Referencia_Validacion_Energetica.mat` |

Conservamos los dos últimos archivos sin modificar su contenido. Corresponden a los archivos originales `Logs_Obs5_Integral.mat` y `obs5_resultados.mat`, respectivamente. El primero contiene `logs` y `p`, utilizados para recalcular las 19 comprobaciones energéticas; el segundo contiene las señales procesadas que usamos como contraste independiente de dicha reconstrucción. La ejecución adicional de validación energética es distinta de los experimentos de comparación principal y robustez: no intercambiamos señales ni acumuladores entre ejecuciones. Los nombres internos de señales `v5_*` se mantienen para respetar el formato de los registros originales.

## Correspondencia con los resultados del artículo

| Modo | Resultados y archivos principales |
|---|---|
| `individual` | Posición, velocidad, errores, esfuerzos efectivos, potencias, pares, energías, saturación y estados de ciclo de los cinco casos; `Indicadores.csv` y figuras EPS por caso. La carga se grafica cuando está registrada. |
| `comparacion` | Cuadro XI: comparación entre integral y no integral reajustado, y columnas de ablación; `Comparacion_Controladores.csv`, `Contraste_*.csv`, figuras comparativas y diferencias en puntos porcentuales. |
| `ablacion` | Comparación específica con Ki=0 y sin resintonizar Kp ni Kd; `Comparacion_Ablacion.csv`, figuras de error, potencia del bus y energía neta. |
| `robustez` | Cuadro XII y figuras de error, perturbación nominal/real y residual, masa transportada, potencia y energía. Se comprueba la finalización de los dos ciclos, las descargas y la masa residual. |
| `energia` | Validación energética adicional: `Comprobaciones_Energeticas.csv`, `Energias_Accionamientos.csv`, `Bases_Temporales.csv`, `Contraste_Balance_Articulo.csv`, gráficas de potencias, pérdidas, residuales y balance. |
| `esfuerzos` | Descomposición de los esfuerzos nominales de izaje y empuje, utilización instantánea de límites, reconstrucción de los pares y saturaciones; `Comprobaciones_Esfuerzos.csv`, `Limites_Accionamientos.csv` y figuras correspondientes. |
| `dinamica` | Cuadro VIII: `Propiedades_Dinamicas.csv`, `Contraste_Dinamica.csv`; simetría, autovalores, dominancia diagonal y residuales de antisimetría. |

Generamos figuras con las mismas magnitudes y unidades de los registros; su composición y aspecto editorial pueden diferir de las figuras maquetadas en el artículo. Los diagramas conceptuales, las capturas del simulador y las comprobaciones geométricas experimentales no se reconstruyen mediante estos registros de control.

## Convenciones y criterios

- Utilizamos las tres coordenadas activas, giro, izaje y empuje, con índices `[1,3,4]` en los vectores articulares de cuatro componentes. Para los esfuerzos efectivos registrados en el orden compatible con ROS `[giro, empuje, izaje]`, reordenamos los canales a `[giro, izaje, empuje]`. No identificamos esos esfuerzos efectivos con el comando neto enviado a Gazebo; la suma con la perturbación externa se comprueba por separado en la validación energética.
- Calculamos RMSE por coordenada, con las unidades originales, sobre el registro completo de seguimiento (incluido homing). No combinamos radianes y metros en un único RMSE sin normalizar. Las energías operativas proceden de los acumuladores registrados. Los valores de energía completa estimada mediante integración trapezoidal de las potencias en kW utilizan el reloj del registro; no los consideramos equivalentes al balance calculado con el reloj físico de Gazebo.
- En las comparaciones de ablación y robustez conservamos el criterio de duración utilizado en los scripts originales: desde el primer ciclo operativo hasta la última muestra del registro. El análisis individual informa también el intervalo hasta la primera marca de finalización, cuando está disponible. Los porcentajes de saturación de esas comparaciones representan muestras saturadas bajo muestreo uniforme de Simulink; en las verificaciones con señales ampliadas empleamos duración física ponderada por el paso del reloj de Gazebo. El caso nominal de robustez es distinto del caso integral de la comparación principal.
- En la validación energética adicional utilizamos las señales ampliadas en W, el tiempo físico registrado en `v5_t`, los parámetros `p` de la misma ejecución y la regla rectangular izquierda hasta la finalización de los dos ciclos, incluyendo el posicionamiento inicial. Convertimos joules a kWh dividiendo por `3.6e6`. El reloj físico puede tener muestras repetidas: dichas muestras aportan un intervalo de integración nulo.
- En la malla dinámica del Cuadro VIII utilizamos elevación en `[-0.4, 0.6]` rad y empuje en `[-5, 0]` m, 101 puntos por variable, giro fijo en cero debido a la independencia de las matrices respecto a esa coordenada y las tres columnas de la identidad como velocidades de evaluación. Calculamos las derivadas de la inercia con paso complejo `h=1e-20`. La verificación comprende 10201 configuraciones y 30603 evaluaciones de Coriolis. El margen de dominancia calculado en esta malla no sustituye la cota analítica global; los residuos cercanos al redondeo pueden variar ligeramente entre plataformas.
- Las variaciones porcentuales se calculan respecto a la configuración de referencia y se dejan como `NaN` cuando el denominador es cero. Un dato ausente tampoco se reemplaza por cero ni por un valor publicado. Los CSV de contraste conservan los resultados calculados, valores publicados y tolerancias de comparación basadas en las cifras impresas (o tolerancias numéricas para residuos cercanos a cero). No imponemos los resultados del artículo como salida del cálculo.

## Resultados y comprobación

Guardamos las salidas en `05_Posprocesamiento/resultados/<fecha_hora>/`, separadas por modo. No es necesario versionar las figuras y tablas regeneradas; los datos originales permanecen en sus carpetas de entrada. Consultamos `Estado_Ejecucion.csv` al finalizar. `Ejecutado` significa que la sección terminó, no que todas las magnitudes estén certificadas; `Revisar` señala discrepancias frente a valores publicados y `Error` indica que no se completó la sección. Las comprobaciones y los CSV detallados deben revisarse antes de declarar reproducidos los resultados. Si falta alguna señal o no se reproduce un valor, conservamos la información disponible e identificamos la discrepancia en lugar de sustituir los datos.

Limitamos el análisis a las configuraciones y señales definitivas descritas. No utilizamos los registros de desarrollo de `pruebas_preliminares` para las comparaciones del artículo.
