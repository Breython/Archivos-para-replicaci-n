#!/bin/bash
# ==============================================================================
# Instalamos las dependencias y compilamos el paquete
# Preparamos nuestro proyecto de simulación de pala electromecánica minera en ROS 2 y Gazebo
# ==============================================================================

set -e

echo "======================================================================"
echo "    INSTALADOR Y COMPILADOR - PALA ELECTROMECÁNICA MINERA ROS 2"
echo "======================================================================"

# 1. Verificamos la distribución ROS 2
if [ -z "$ROS_DISTRO" ]; then
    if [ -f "/opt/ros/humble/setup.bash" ]; then
        echo "[INFO] Cargando ROS 2 Humble..."
        source /opt/ros/humble/setup.bash
    else
        echo "[ERROR] No se detectó ROS 2 Humble instalado en /opt/ros/humble."
        echo "Por favor instale ROS 2 Humble en Ubuntu 22.04 LTS antes de continuar."
        exit 1
    fi
else
    echo "[INFO] ROS 2 detectado: $ROS_DISTRO"
fi

# 2. Instalamos los paquetes y dependencias mediante APT
echo "[INFO] Instalando dependencias de ROS 2, Gazebo y Controladores..."
sudo apt-get update -y
sudo apt-get install -y \
    python3-colcon-common-extensions \
    ros-$ROS_DISTRO-xacro \
    ros-$ROS_DISTRO-robot-state-publisher \
    ros-$ROS_DISTRO-gazebo-ros \
    ros-$ROS_DISTRO-gazebo-ros-pkgs \
    ros-$ROS_DISTRO-gazebo-ros2-control \
    ros-$ROS_DISTRO-ros2-control \
    ros-$ROS_DISTRO-ros2-controllers \
    ros-$ROS_DISTRO-joint-state-broadcaster \
    ros-$ROS_DISTRO-forward-command-controller

# 3. Detectamos el directorio raíz del workspace (padre de src)
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

echo "[INFO] Directorio del Workspace: $WS_DIR"
cd "$WS_DIR"

# 4. Compilamos con colcon
echo "[INFO] Compilando paquetes con colcon..."
colcon build --symlink-install

echo "======================================================================"
echo "   ¡COMPILACIÓN EXITOSA!"
echo "======================================================================"
echo "Para iniciar la simulación, ejecute en una terminal:"
echo ""
echo "   cd $WS_DIR"
echo "   source install/setup.bash"
echo "   ros2 launch pala_electromecanica_description gazebo.launch.py"
echo "======================================================================"
