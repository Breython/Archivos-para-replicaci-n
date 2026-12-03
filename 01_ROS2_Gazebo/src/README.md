# Simulación de Pala Electromecánica Minera en ROS 2 y Gazebo

**Autor:** Breython Arana  
**Correo:** barana@unsa.edu.pe  
**Plataforma de desarrollo:** Ubuntu 22.04 LTS (Jammy Jellyfish)  
**Middleware:** ROS 2 Humble Hawksbill  
**Simulador:** Gazebo Classic 11  

---

## 1. Descripción del proyecto

En este proyecto implementamos el modelado cinemático, dinámico y la simulación física de una **Pala Electromecánica Minera** de gran escala en el entorno virtual de **Gazebo 11**, integrada con el ecosistema de control **ROS 2 Humble**.

### Características principales de nuestro modelo
- **Modelo Cinemático y Dinámico (URDF / Xacro):**
  - **Base fija y chasis inferior:** Apoyado sólidamente en el piso de la mina.
  - **Caceta (`r1`):** Superestructura rotatoria (360° / ±140° de rango operativo) para giro entre el frente de carguío y el camión de descarga.
  - **Soporte (`r2`):** Brazo y pluma de elevación para control vertical de la trayectoria de excavación.
  - **Pala / Cuchara (`d1`):** Articulación prismática de penetración y empuje hacia el banco de mineral.
- **Entorno Minero Realista (`pala_mina.world`):**
  - Terreno modelado mediante técnica *heightmap* de alta resolución que recrea las terrazas y talud de una mina a cielo abierto.
  - **Excavación fluida sin trabas:** El terreno es puramente visual/decorativo, mientras que las orugas descansan sobre una base sólida calibrada en $Z=0$, evitando que la cuchara colisione de forma elástica indeseada con el suelo del simulador.
  - Camión minero de extracción de alto tonelaje (CAEX) posicionado en la zona de aculatamiento y descarga.
- **Control y Actuación en Esfuerzo (`ros2_control`):**
  - Controlador `forward_command_controller/ForwardCommandController` en modo esfuerzo (`effort`), listo para recibir consignas directas desde nodos ROS 2, scripts en Python o modelos de control PID / Dinámico en **MATLAB & Simulink**.

---

## 2. Requisitos del sistema

Para compilar y ejecutar nuestro proyecto recomendamos una PC o máquina virtual con:

| Componente | Requisito Recomendado |
|---|---|
| **Sistema Operativo** | Ubuntu 22.04 LTS (Jammy Jellyfish) |
| **Distribución ROS 2** | ROS 2 Humble Hawksbill (`desktop` o `ros-base`) |
| **Simulador** | Gazebo Classic 11 (`gazebo` / `ros-humble-gazebo-*`) |
| **Compilador** | `colcon` y `ament_cmake` |
| **Python** | Python 3.10+ |

---

## 3. Instalación y compilación

> [!IMPORTANT]
> Si disponemos únicamente de la carpeta `src`, seguimos estos pasos para crear el espacio de trabajo (*workspace*), compilar y ejecutar.

### Paso 1: Crear el Workspace de ROS 2

Abrimos una terminal en Ubuntu (`Ctrl + Alt + T`) y ejecutamos:

```bash
# 1. Creamos el directorio principal del workspace
mkdir -p ~/pala_ws

# 2. Copiamos la carpeta 'src' descargada dentro de ~/pala_ws
# Comprobamos que la estructura resultante sea:
# ~/pala_ws/
# └── src/
#     ├── README.md
#     ├── instalar_y_compilar.sh
#     ├── iniciar_simulacion.sh
#     └── pala_electromecanica_description/
```

### Paso 2: Opción A — Instalación y Compilación Automática (Recomendada)

Incluimos en `src` un script para instalar las dependencias y compilar el proyecto:

```bash
cd ~/pala_ws/src
chmod +x instalar_y_compilar.sh iniciar_simulacion.sh
./instalar_y_compilar.sh
```

Con este script instalamos las dependencias con `apt` y compilamos el paquete con `colcon`.

---

### Paso 2: Opción B — Instalación y Compilación Manual

Como alternativa, ejecutamos los comandos de manera manual:

#### 1. Instalamos paquetes y dependencias de ROS 2 y Gazebo:
```bash
sudo apt update
sudo apt install -y \
    python3-colcon-common-extensions \
    ros-humble-xacro \
    ros-humble-robot-state-publisher \
    ros-humble-gazebo-ros \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-gazebo-ros2-control \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-joint-state-broadcaster \
    ros-humble-forward-command-controller
```

#### 2. Compilamos el workspace con `colcon`:
```bash
cd ~/pala_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

---

## 4. Inicio de la simulación en Gazebo

Una vez compilado el espacio de trabajo, lanzamos la simulación con el siguiente comando:

```bash
cd ~/pala_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch pala_electromecanica_description gazebo.launch.py
```

*(También podemos ejecutar `./src/iniciar_simulacion.sh`).*

### ¿Qué obtenemos al lanzar?
1. Iniciamos **Gazebo** cargando el mundo de la mina (`pala_mina.world`), el terreno con relieve y el camión minero CAEX.
2. Procesamos el archivo `xacro` y generamos el modelo con sus colores industriales (amarillo y negro grafito).
3. Generamos la pala en el centro de la escena y activamos automáticamente:
   - `joint_state_broadcaster` (publicador del estado de articulaciones).
   - `effort_controller` (controlador de esfuerzo).

---

## 5. Control y demostración de movimiento

### Método 1: Ejecutar la Rutina de Demostración Automática (Python)
Para verificar la respuesta de los controladores y el movimiento en los tres ejes (rotación, elevación y penetración), abrimos una **segunda terminal** y ejecutamos:

```bash
cd ~/pala_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run pala_electromecanica_description prueba_movimiento.py
```

Observamos en Gazebo cómo la caceta gira, el soporte se eleva y la cuchara se extiende coordinadamente siguiendo una trayectoria sinusoidal de prueba.

---

### Método 2: Control Manual mediante Comandos ROS 2 CLI
Podemos enviar consignas de esfuerzo directamente desde la terminal a través del tópico `/effort_controller/commands`:

```bash
cd ~/pala_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

# Enviamos esfuerzos mediante Float64MultiArray en orden: [r1_giro, d1_empuje, r2_elevacion]
# Ejemplo: giramos la caceta y elevamos la pluma
ros2 topic pub --once /effort_controller/commands std_msgs/msg/Float64MultiArray "{data: [2000000.0, 500000.0, 3000000.0]}"
```

Regresamos las consignas a cero:
```bash
ros2 topic pub --once /effort_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0]}"
```

---

### Método 3: Monitoreo de Articulaciones en Tiempo Real
Visualizamos las posiciones angulares/lineales, velocidades y esfuerzos leídos por los sensores de Gazebo:

```bash
ros2 topic echo /joint_states
```

---

### Método 4: Conexión con MATLAB & Simulink
Para conectar un algoritmo de control PID o modelo dinámico desde **MATLAB**:
1. Conectamos el nodo MATLAB con ROS 2:
   ```matlab
   ros2Node = ros2node('matlab_control_node');
   pub = ros2publisher(ros2Node, '/effort_controller/commands', 'std_msgs/Float64MultiArray');
   sub = ros2subscriber(ros2Node, '/joint_states', 'sensor_msgs/JointState');
   ```
2. Enviamos los vectores de control en el orden `[r1, d1, r2]` para interactuar en tiempo real con la simulación en Gazebo.

---

## 6. Mapeo de articulaciones y tópicos

| Articulación | Tipo | Función | Límites Físicos |
|---|---|---|---|
| **`r1`** | Revoluta (Giro) | Rotación de la Caceta sobre el eje Z | $-140^\circ$ a $+140^\circ$ ($-2.44$ a $+2.44$ rad) |
| **`r2`** | Revoluta (Elevación) | Izaje / Elevación del Soporte y Pluma | $-20^\circ$ a $+50^\circ$ ($-0.35$ a $+0.87$ rad) |
| **`d1`** | Prismática (Empuje) | Avance / Penetración de la Pala/Cuchara | $-4.9$ m a $+0.9$ m |

### Tópicos Principales:
- **Entrada de Control:** `/effort_controller/commands` (`std_msgs/msg/Float64MultiArray`)  
  *Orden:* `[esfuerzo_r1, esfuerzo_d1, esfuerzo_r2]` (en N·m para `r1`/`r2` y N para `d1`).
- **Salida de Telemetría:** `/joint_states` (`sensor_msgs/msg/JointState`)  
  *Variables:* `position`, `velocity`, `effort`.
- **Descripción del Robot:** `/robot_description` (`std_msgs/msg/String`).

---

## 7. Estructura de archivos del paquete

```
src/
├── README.md                                  # Este documento con las instrucciones completas
├── instalar_y_compilar.sh                     # Script para instalar paquetes y compilar automáticamente
├── iniciar_simulacion.sh                      # Script para ejecutar Gazebo en un solo comando
└── pala_electromecanica_description/          # Paquete ROS 2 del robot
    ├── CMakeLists.txt                         # Reglas de compilación e instalación ament_cmake
    ├── package.xml                            # Metadatos y dependencias ROS 2
    ├── model.config                           # Configuración estándar de modelo para Gazebo
    ├── config/
    │   └── controller.yaml                    # Configuración de ros2_control (joint_state y effort_controller)
    ├── launch/
    │   └── gazebo.launch.py                   # Launch file de ROS 2 (carga mundo, urdf, spawn y controladores)
    ├── materials/
    │   └── textures/
    │       └── heightmap_mina.png             # Textura de elevación para el relieve de la mina
    ├── meshes/                                # Mallas 3D en formato STL
    │   ├── base_link.stl                      # Orugas y chasis inferior
    │   ├── caceta_link_1.stl                  # Superestructura rotatoria
    │   ├── soporte_link_1.stl                 # Pluma y cuerpo de elevación
    │   └── cuchara_link_1.stl                 # Cuchara y mango de excavación
    ├── scripts/
    │   └── prueba_movimiento.py               # Nodo ROS 2 de prueba para mover las 3 articulaciones
    ├── urdf/
    │   ├── materials.xacro                    # Definición de materiales y paleta de colores
    │   ├── pala_electromecanica.trans         # Transmisiones mecánicas
    │   └── pala_electromecanica.xacro         # Modelo cinemático completo y plugin ros2_control
    └── worlds/
        └── pala_mina.world                    # Mundo minero con heightmap, plataforma sólida y camión CAEX
```

---

## 8. Solución de problemas frecuentes

1. **Gazebo abre con pantalla en negro o se congela al inicio (Máquina Virtual / Sin GPU dedicada):**  
   Si trabajamos en VirtualBox, VMware o una laptop con gráficos integrados Intel, podemos activar la renderización por software antes de lanzar:
   ```bash
   export LIBGL_ALWAYS_SOFTWARE=1
   ros2 launch pala_electromecanica_description gazebo.launch.py
   ```

2. **Error `Package 'pala_electromecanica_description' not found`:**  
   Comprobamos que ejecutamos `colcon build` y cargamos el entorno con:
   ```bash
   source install/setup.bash
   ```

3. **Gazebo se cerró inesperadamente y no permite volver a abrir (Dirección en uso):**  
   Cerramos los procesos residuales del simulador si corresponde:
   ```bash
   killall -9 gzserver gzclient
   ```

4. **Error de permisos al ejecutar scripts `.sh` o `.py`:**  
   Otorgamos permisos de ejecución:
   ```bash
   chmod +x src/*.sh src/pala_electromecanica_description/scripts/*.py
   ```
