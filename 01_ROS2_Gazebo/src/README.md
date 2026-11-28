# Simulación de Pala Electromecánica Minera en ROS 2 y Gazebo

**Autor:** Breython Arana  
**Correo:** barana@unsa.edu.pe  
**Plataforma de desarrollo:** Ubuntu 22.04 LTS (Jammy Jellyfish)  
**Middleware:** ROS 2 Humble Hawksbill  
**Simulador:** Gazebo Classic 11  

---

## 📌 1. Descripción del Proyecto

Este proyecto implementa el modelado cinemático, dinámico y la simulación física completa de una **Pala Electromecánica Minera** de gran escala en el entorno virtual de **Gazebo 11**, integrada con el ecosistema de control **ROS 2 Humble**.

### Características Principales:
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

## 📋 2. Requisitos del Sistema

Para compilar y ejecutar este proyecto se recomienda contar con una PC o máquina virtual con:

| Componente | Requisito Recomendado |
|---|---|
| **Sistema Operativo** | Ubuntu 22.04 LTS (Jammy Jellyfish) |
| **Distribución ROS 2** | ROS 2 Humble Hawksbill (`desktop` o `ros-base`) |
| **Simulador** | Gazebo Classic 11 (`gazebo` / `ros-humble-gazebo-*`) |
| **Compilador** | `colcon` y `ament_cmake` |
| **Python** | Python 3.10+ |

---

## 🚀 3. Guía de Instalación y Compilación desde Cero

> [!IMPORTANT]
> Si descargó únicamente la carpeta `src` desde Google Drive, siga estos sencillos pasos para crear su espacio de trabajo (*workspace*), compilar y ejecutar.

### Paso 1: Crear el Workspace de ROS 2

Abra una terminal en Ubuntu (`Ctrl + Alt + T`) y ejecute:

```bash
# 1. Crear el directorio principal del workspace
mkdir -p ~/pala_ws

# 2. Mover o copiar la carpeta 'src' descargada dentro de ~/pala_ws
# La estructura resultante debe ser exactamente:
# ~/pala_ws/
# └── src/
#     ├── README.md
#     ├── instalar_y_compilar.sh
#     ├── iniciar_simulacion.sh
#     └── pala_electromecanica_description/
```

### Paso 2: Opción A — Instalación y Compilación Automática (Recomendada)

Dentro de la carpeta `src` se incluye un script que instala automáticamente todas las librerías necesarias y compila el proyecto:

```bash
cd ~/pala_ws/src
chmod +x instalar_y_compilar.sh iniciar_simulacion.sh
./instalar_y_compilar.sh
```

El script se encargará de instalar las dependencias con `apt` y compilar el paquete con `colcon`.

---

### Paso 2: Opción B — Instalación y Compilación Manual

Si prefiere ejecutar cada comando de manera manual:

#### 1. Instalar paquetes y dependencias de ROS 2 y Gazebo:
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

#### 2. Compilar el Workspace con `colcon`:
```bash
cd ~/pala_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

---

## 🎮 4. Cómo Iniciar la Simulación en Gazebo

Una vez compilado el espacio de trabajo, lance la simulación con el siguiente comando:

```bash
cd ~/pala_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch pala_electromecanica_description gazebo.launch.py
```

*(O de forma directa ejecutando `./src/iniciar_simulacion.sh`).*

### ¿Qué sucederá al lanzar?
1. Se iniciará **Gazebo** cargando el mundo de la mina (`pala_mina.world`), el terreno con relieve y el camión minero CAEX.
2. Se procesará el archivo `xacro` generando el modelo con sus colores industriales (amarillo y negro grafito).
3. Se generará la pala en el centro de la escena y se activarán automáticamente:
   - `joint_state_broadcaster` (publicador del estado de articulaciones).
   - `effort_controller` (controlador de esfuerzo).

---

## 🕹️ 5. Control y Demostración de Movimiento

### Método 1: Ejecutar la Rutina de Demostración Automática (Python)
Para verificar de inmediato que los controladores responden y la pala se mueve suavemente en sus 3 ejes (rotación, elevación y penetración), abra una **segunda terminal** y ejecute:

```bash
cd ~/pala_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run pala_electromecanica_description prueba_movimiento.py
```

Verá en Gazebo cómo la caceta gira, el soporte se eleva y la cuchara se extiende coordinadamente siguiendo una trayectoria sinusoidal de prueba.

---

### Método 2: Control Manual mediante Comandos ROS 2 CLI
Puede enviar consignas de esfuerzo directamente desde la terminal a través del tópico `/effort_controller/commands`:

```bash
cd ~/pala_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

# El mensaje Float64MultiArray recibe esfuerzos en orden: [r1_giro, d1_empuje, r2_elevacion]
# Ejemplo: Girar la caceta y elevar la pluma
ros2 topic pub --once /effort_controller/commands std_msgs/msg/Float64MultiArray "{data: [2000000.0, 500000.0, 3000000.0]}"
```

Para regresar las consignas a cero:
```bash
ros2 topic pub --once /effort_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0]}"
```

---

### Método 3: Monitoreo de Articulaciones en Tiempo Real
Para visualizar las posiciones angulares/lineales, velocidades y esfuerzos leídos por los sensores de Gazebo:

```bash
ros2 topic echo /joint_states
```

---

### Método 4: Conexión con MATLAB & Simulink
Si desea conectar un algoritmo de control PID o modelo dinámico desde **MATLAB**:
1. Conecte el nodo MATLAB con ROS 2:
   ```matlab
   ros2Node = ros2node('matlab_control_node');
   pub = ros2publisher(ros2Node, '/effort_controller/commands', 'std_msgs/Float64MultiArray');
   sub = ros2subscriber(ros2Node, '/joint_states', 'sensor_msgs/JointState');
   ```
2. Envíe los vectores de control en el orden `[r1, d1, r2]` para interactuar en tiempo real con la simulación en Gazebo.

---

## 📐 6. Mapeo de Articulaciones y Tópicos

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

## 📂 7. Estructura de Archivos del Paquete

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

## 🛠️ 8. Solución de Problemas Frecuentes (Troubleshooting)

1. **Gazebo abre con pantalla en negro o se congela al inicio (Máquina Virtual / Sin GPU dedicada):**  
   Si corre en VirtualBox, VMware o una laptop con gráficos integrados Intel, active la aceleración por software antes de lanzar:
   ```bash
   export LIBGL_ALWAYS_SOFTWARE=1
   ros2 launch pala_electromecanica_description gazebo.launch.py
   ```

2. **Error `Package 'pala_electromecanica_description' not found`:**  
   Asegúrese de haber ejecutado `colcon build` y haber cargado el entorno con:
   ```bash
   source install/setup.bash
   ```

3. **Gazebo se cerró inesperadamente y no permite volver a abrir (Dirección en uso):**  
   Mate cualquier proceso residual en segundo plano:
   ```bash
   killall -9 gzserver gzclient
   ```

4. **Error de permisos al ejecutar scripts `.sh` o `.py`:**  
   Otorgue permisos de ejecución:
   ```bash
   chmod +x src/*.sh src/pala_electromecanica_description/scripts/*.py
   ```
