# Modelado dinámico y evaluación del desempeño energético y de seguimiento de una pala eléctrica minera mediante control Backstepping

**Autores:** Breython Henner Arana Puma y Luis Fernando Checasaca Zevallos.

En este repositorio compartimos el material suplementario para reproducir los modelos y experimentos de cosimulación MATLAB/Simulink–ROS 2/Gazebo de nuestro artículo. Incluimos el modelo geométrico y dinámico de la pala, los accionamientos equivalentes, los controladores Backstepping y los registros de simulación.

## 1. Estructura del repositorio

```text
01_ROS2_Gazebo/
└── src/                         # Paquete ROS 2, XACRO, mundo y guía de instalación
02_Modelado/                     # Cinemática y generación simbólica de la dinámica
└── generadas/                   # Funciones M, C, G y energía
03_Control/
├── integral/                    # Backstepping integral
├── no_integral/                 # Backstepping no integral reajustado
├── ablacion_ki0/                # Ablación de la acción integral
└── robustez/                    # Sensibilidad a la resistencia de excavación
    └── pruebas_preliminares/    # Registros de desarrollo, no definitivos
04_Auxiliares_desarrollo/         # Copias MATLAB externas de desarrollo
├── integral/
├── no_integral/
├── ablacion_ki0/
└── robustez/
05_Posprocesamiento/            # Reproducción de resultados
├── Reproducir_Resultados.m
├── README.md
└── datos_validacion/            # Registros de validación energética
```

Utilizamos los archivos `.slx` como implementaciones de referencia de cada experimento. Almacenamos los parámetros efectivos en el **Model Workspace** de cada modelo e incorporamos los algoritmos de control, terreno, accionamientos y energía en sus bloques **MATLAB Function**. Conservamos junto a cada modelo las funciones externas `Matriz_M3.m`, `Matriz_C3.m` y `Vector_G3.m`, invocadas por el bloque `evaluador_dinamico`, así como las dependencias de comunicación ROS 2. Separamos las copias auxiliares de desarrollo en [`04_Auxiliares_desarrollo`](04_Auxiliares_desarrollo/README.md), sin alterar su contenido. Algunas corresponden a revisiones anteriores de los bloques internos y no representan la configuración definitiva. Para reproducir los experimentos, utilizamos el SLX y su carpeta de ejecución, sin agregar la carpeta de auxiliares al path de MATLAB ni ejecutar `Parametros_Integralp3.m` como inicialización.

## 2. Entorno de cosimulación

| Componente | Configuración de referencia |
|---|---|
| Sistema operativo | Ubuntu 22.04 LTS |
| MATLAB/Simulink | R2026a Update 5 |
| ROS 2 | Humble Hawksbill |
| Gazebo | Classic 11 |
| Solucionador Simulink | ode4, paso fijo de 0.01 s |
| Muestreo de control, terreno y publicación | 0.01 s |
| Motor físico Gazebo | ODE / QuickStep |
| Paso físico de Gazebo | 0.001 s |
| Frecuencia de ros2_control | 100 Hz |
| Reloj de simulación | Tiempo simulado de ROS 2/Gazebo |

Utilizamos MATLAB con Simulink y ROS Toolbox para la cosimulación, y Symbolic Math Toolbox cuando regeneramos las funciones dinámicas simbólicas. Describimos la instalación de ROS 2 y las dependencias del simulador en la [guía de instalación de Gazebo](01_ROS2_Gazebo/src/README.md).

## 3. Instalación y arranque de Gazebo

Descargamos el repositorio:

```bash
git clone https://github.com/Breython/Archivos-para-replicaci-n.git
cd Archivos-para-replicaci-n
```

Desde la raíz del repositorio, creamos un espacio de trabajo ROS 2 nuevo y copiamos el paquete:

```bash
mkdir -p ~/pala_ws
cp -r 01_ROS2_Gazebo/src ~/pala_ws/
cd ~/pala_ws/src
chmod +x instalar_y_compilar.sh iniciar_simulacion.sh
./instalar_y_compilar.sh
```

Si ya contamos con un espacio de trabajo `pala_ws`, revisamos su contenido antes de copiar los archivos para evitar mezclar versiones. Para la instalación manual, seguimos la guía anterior.

Iniciamos la simulación en una terminal:

```bash
cd ~/pala_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch pala_electromecanica_description gazebo.launch.py
```

Comprobamos en otra terminal, con el entorno ROS 2 cargado, la publicación de estados articulares y la disponibilidad del controlador de esfuerzo:

```bash
ros2 topic list
ros2 topic echo /joint_states --once
ros2 control list_controllers
```

Los tópicos principales utilizados por la cosimulación son:

| Tópico | Tipo de mensaje |
|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` |
| `/effort_controller/commands` | `std_msgs/msg/Float64MultiArray` |

El orden del comando de esfuerzo ROS es `[r1, d1, r2]`, correspondiente a giro, empuje y elevación. El orden de las coordenadas activas del artículo es `[θ1, θ3, d4]`, correspondiente a giro, elevación y empuje.

### 3.1. Tratamiento de interrupciones de comunicación

Procesamos los estados articulares suponiendo el orden establecido en la configuración ROS 2 del modelo publicado. Antes de iniciar la cosimulación, comprobamos la correspondencia entre los nombres y el orden de las articulaciones recibidas en `/joint_states` y los esperados por el modelo.

Consideramos un tiempo máximo de 0.5 s sin recibir estados articulares nuevos para detectar fallos de comunicación. Ante la señal de fallo, el bloque MATLAB Function `Preparar_Msg_ROS2` mantiene el último comando neto válido, que incluye los esfuerzos efectivos de los accionamientos y las perturbaciones externas. Esta retención del comando no equivale a un frenado ni a una parada mecánica segura.

Limitamos este tratamiento al entorno de cosimulación. No constituye una estrategia de seguridad industrial validada ni una comprobación experimental del comportamiento de una pala eléctrica real ante la pérdida de comunicación.

## 4. Modelado cinemático y dinámico

En la carpeta [`02_Modelado`](02_Modelado) incluimos los parámetros físicos, las transformaciones cinemáticas y las funciones dinámicas de la planta reducida. Para regenerar simbólicamente las matrices, abrimos MATLAB en dicha carpeta y ejecutamos:

```matlab
Generar_Dinamica_Pala3
```

Guardamos las funciones generadas de inercia, Coriolis y gravedad en `02_Modelado/generadas`. Conservamos copias de `Matriz_M3.m`, `Matriz_C3.m` y `Vector_G3.m` en cada carpeta de experimento. No necesitamos regenerarlas para utilizar los modelos publicados.

## 5. Selección de los experimentos

| Experimento | Carpeta | Modelo Simulink | Registro de referencia |
|---|---|---|---|
| Integral | `integral` | [`backes_int.slx`](03_Control/integral/backes_int.slx) | [`out1.mat`](03_Control/integral/out1.mat) |
| No integral reajustado | `no_integral` | [`backes_no_integral.slx`](03_Control/no_integral/backes_no_integral.slx) | [`out1.mat`](03_Control/no_integral/out1.mat) |
| Ablación | `ablacion_ki0` | [`backes_no_int_ki0.slx`](03_Control/ablacion_ki0/backes_no_int_ki0.slx) | [`out1_ki0.mat`](03_Control/ablacion_ki0/out1_ki0.mat) |
| Robustez nominal | `robustez` | [`backes_int_robustez.slx`](03_Control/robustez/backes_int_robustez.slx) | [`robusto0.mat`](03_Control/robustez/robusto0.mat) |
| Robustez +10 % | `robustez` | [`backes_int_robustez.slx`](03_Control/robustez/backes_int_robustez.slx) | [`out1robusto10.mat`](03_Control/robustez/out1robusto10.mat) |

Para la ablación también incluimos `03_Control/ablacion_ki0/out1.mat`, correspondiente al registro integral de referencia. Identificamos siempre por su ruta completa los archivos `out1.mat`, pues repetimos ese nombre en diferentes carpetas. Conservamos los registros preliminares de +10 % y +20 % en [`03_Control/robustez/pruebas_preliminares`](03_Control/robustez/pruebas_preliminares/README.md), separados de los registros definitivos.

Las ganancias de las tres coordenadas activas, en orden giro, elevación y empuje, son:

| Configuración | Kp | Ki | Kd |
|---|---|---|---|
| Integral | diag(2.66, 4, 8.5) | diag(1.77, 4, 7) | diag(10, 10, 65) |
| No integral reajustado | diag(2.66, 4, 1) | 0 | diag(10, 10, 800000) |
| Ablación | diag(2.66, 4, 8.5) | 0 | diag(10, 10, 65) |
| Robustez | diag(2.66, 4, 8.5) | diag(1.77, 4, 7) | diag(10, 10, 65) |

Conservamos vectores de cuatro componentes en algunas interfaces internas por compatibilidad. La segunda coordenada permanece restringida y no participa en el control; extraemos las coordenadas activas mediante los índices `[1,3,4]`.

## 6. Ejecución de cada modelo

1. Iniciamos Gazebo y verificamos que los tópicos ROS 2 se encuentran disponibles.
2. Abrimos MATLAB en la carpeta específica del experimento, dentro de `03_Control`. Evitamos agregar simultáneamente al path todas las carpetas de control, ya que contienen funciones con nombres repetidos.
3. Abrimos el archivo SLX indicado en la tabla. Verificamos las ganancias en el Model Workspace (Model Explorer) y la configuración del solucionador.
4. Comprobamos que MATLAB y Gazebo utilizan el mismo dominio ROS 2 y que existe comunicación entre ambos entornos.
5. Ejecutamos el modelo desde Simulink, sin ejecutar simultáneamente el nodo de demostración de movimiento ni otros publicadores de esfuerzos.
6. Permitimos que se complete el posicionamiento inicial y los dos ciclos de excavación, transporte y descarga. Comprobamos el retorno a la condición final y las señales registradas.
7. Guardamos los resultados nuevos con un nombre distinto de los registros originales. Reiniciamos Gazebo y detenemos/cerramos el modelo antes de comenzar otro caso, de modo que se restablezcan los estados iniciales y persistentes.

Por ejemplo, desde la carpeta `03_Control/integral`, abrimos el modelo mediante:

```matlab
open_system('backes_int.slx')
```

El horizonte de planificación de referencia es de 300 s para los casos generales y 400 s para la ablación. El `StopTime` guardado en cada SLX puede ser más corto que ese horizonte: en particular, el modelo integral publicado está configurado con 236 s. Si es necesario, ampliamos el tiempo máximo para completar los dos ciclos. Determinamos el tiempo operativo efectivo a partir de las señales de fase y ciclo, sin identificarlo automáticamente con el `StopTime` del modelo. Al comparar ejecuciones, mantenemos los mismos criterios de inicio y final de la etapa operativa.

## 7. Reproducción de la prueba de sensibilidad (+10 %)

Abrimos `03_Control/robustez/backes_int_robustez.slx`. Dentro del bloque MATLAB Function `Modelo_Terreno_Pala`, localizamos la variable `gamma_F`, identificada en la sección de parámetros de robustez.

Para el caso nominal:

```matlab
gamma_F = 1.00;
```

Para el caso perturbado:

```matlab
gamma_F = 1.10;
```

Publicamos el modelo guardado en la configuración nominal. Realizamos ambas ejecuciones por separado y conservamos los demás parámetros y ganancias. Utilizamos una copia del modelo para mantener intacta la versión nominal del repositorio.

Calculamos por separado la perturbación nominal compensada por el controlador y la perturbación real incorporada al comando enviado a Gazebo:

```matlab
tau_terreno      = Q_corte + Q_peso;
tau_terreno_real = gamma_F*Q_corte + Q_peso;
```

Incrementamos únicamente la resistencia al corte. El peso de la carga y la estimación nominal del controlador permanecen sin ese incremento. Para el caso perturbado, el residual no compensado equivale a `0.10*Q_corte`.

Utilizamos los registros `robusto0.mat` y `out1robusto10.mat` para la comparación nominal/+10 %, respectivamente.

### 7.1. Tolerancias de llegada y trazabilidad de las pruebas

Durante el desarrollo de las pruebas de robustez, identificamos dificultades para completar las transiciones entre fases cuando las desviaciones de seguimiento impedían cumplir las tolerancias de llegada. Por ello, incorporamos al generador de trayectorias una lógica de flexibilización que habilita tolerancias secundarias después de 8 s de espera, sin modificar la formulación de la ley de control Backstepping.

En el bloque interno `generador_trayectorias` utilizamos las siguientes tolerancias, en el orden giro, elevación y empuje:

| Magnitud | Base | Secundaria tras 8 s de espera |
|---|---|---|
| Posición (rad, rad, m) | [0.08, 0.08, 0.20] | [0.12, 0.12, 0.45] |
| Velocidad (rad/s, rad/s, m/s) | [0.02, 0.02, 0.05] | [0.04, 0.04, 0.06] |

Establecemos un tiempo base de asentamiento de 2 s. Aplicamos la flexibilización a las condiciones de transición del generador, sin sustituir la comprobación de llegada del bloque de terreno para iniciar la descarga. Incorporamos estos parámetros en los cuatro modelos SLX publicados. Para reproducir la comparación de robustez, mantenemos la misma configuración y variamos únicamente `gamma_F`.

Durante las pruebas preliminares obtuvimos ciclos incompletos con material residual en los registros `out1robustez10.mat` y `out1robustez20.mat`, anteriores a la incorporación de dicha flexibilización. En la prueba preliminar del 20 % también registramos saturación. Conservamos ambos archivos sin modificar sus datos en la [carpeta de pruebas preliminares](03_Control/robustez/pruebas_preliminares/README.md), donde detallamos su procedencia y las limitaciones de su trazabilidad.

Limitamos la evaluación definitiva del artículo al par nominal/+10 %. No afirmamos que la configuración definitiva complete satisfactoriamente los ciclos ante un incremento del 20 %.

## 8. Criterios de medición y análisis de los resultados

En los bloques internos `Actuadores_Pala` y `Potencia_aplicada` implementamos la conversión de esfuerzos, los límites de par/potencia, las eficiencias de transmisión y la potencia eléctrica estimada. Incorporamos la contribución axial del cable en la fuerza efectiva de empuje y obtenemos la potencia mecánica del par efectivo del motor y su velocidad angular.

Calculamos la potencia instantánea también durante el posicionamiento inicial y restringimos la acumulación de energía a la etapa operativa de dos ciclos. Utilizamos las mismas convenciones y criterios de medición para las configuraciones comparadas. La energía potencialmente regenerable no constituye una medición de energía efectivamente recuperada en una máquina real.

Con los archivos `.mat` consultamos los registros de las ejecuciones originales sin volver a ejecutar la cosimulación. Por ejemplo, inspeccionamos las variables almacenadas desde la raíz del repositorio:

```matlab
archivo = fullfile('03_Control','integral','out1.mat');
whos('-file', archivo)
registro = load(archivo);
```

Conservamos las definiciones, unidades y ventanas temporales de los indicadores especificados en el artículo. Distinguimos la comparación principal entre controladores sintonizados independientemente, la ablación con ganancias proporcional y derivativa idénticas, y la prueba de sensibilidad con resistencia adicional no compensada.

Incluimos el programa [`Reproducir_Resultados.m`](05_Posprocesamiento/Reproducir_Resultados.m) y los registros adicionales de validación energética en [`05_Posprocesamiento`](05_Posprocesamiento/README.md). Con este programa reconstruimos los indicadores y las figuras numéricas de seguimiento, energía, ablación y robustez, y verificamos las propiedades dinámicas y los esfuerzos a partir de los registros y matrices de referencia. Desde la raíz del repositorio, ejecutamos en MATLAB:

```matlab
addpath(fullfile(pwd,'05_Posprocesamiento'));
Reproducir_Resultados('todo');
```

Para este posprocesamiento no iniciamos ROS 2 ni Gazebo. Consultamos el [README de posprocesamiento](05_Posprocesamiento/README.md) para conocer las rutas, convenciones, bases temporales, modos de ejecución y criterios de contraste. Revisamos `Estado_Ejecucion.csv` y los archivos de contraste antes de considerar reproducidos los resultados. No afirmamos que las figuras regeneradas reproduzcan exactamente la maquetación editorial ni que el programa reconstruya las capturas y diagramas conceptuales.

## 9. Alcance y limitaciones

Desarrollamos una representación equivalente para evaluación mediante cosimulación. No incorporamos inercias de los rotores ni las contribuciones inerciales de la carga útil en las matrices nominales; representamos el efecto gravitatorio del material como esfuerzo externo. Consideramos rendimientos constantes, límites estimados de los accionamientos y una ley equivalente de resistencia del terreno sin calibración geotécnica experimental.

Limitamos nuestra demostración de estabilidad al modelo nominal en tiempo continuo bajo las hipótesis del artículo. Restringimos los resultados de sensibilidad a los escenarios evaluados y no constituyen una demostración formal de estabilidad robusta ante perturbaciones arbitrarias. Las diferencias en el instante de recepción de los estados y en las transiciones de fase pueden producir variaciones entre ejecuciones de cosimulación.

## 10. Referencia del trabajo

B. H. Arana Puma y L. F. Checasaca Zevallos, «Modelado dinámico y evaluación del desempeño energético y de seguimiento de una pala eléctrica minera mediante control Backstepping».

Repositorio: <https://github.com/Breython/Archivos-para-replicaci-n>.
