#!/bin/bash
# ==============================================================================
# Iniciamos la simulación en Gazebo
# ==============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

# Cargamos el entorno de ROS 2 si aún no está cargado
if [ -z "$ROS_DISTRO" ]; then
    source /opt/ros/humble/setup.bash
fi

# Cargamos el workspace compilado
if [ -f "$WS_DIR/install/setup.bash" ]; then
    source "$WS_DIR/install/setup.bash"
else
    echo "[ERROR] No se encontró el archivo $WS_DIR/install/setup.bash."
    echo "Por favor ejecute primero ./instalar_y_compilar.sh o 'colcon build' en $WS_DIR"
    exit 1
fi


echo "[INFO] Iniciando simulación de la Pala Electromecánica Minera en Gazebo..."
export GAZEBO_IP=127.0.0.1
export GAZEBO_MASTER_URI=http://127.0.0.1:11345
ros2 launch pala_electromecanica_description gazebo.launch.py
