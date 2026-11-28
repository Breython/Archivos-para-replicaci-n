import os
import re
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    pkg_name = 'pala_electromecanica_description'
    pkg_share = get_package_share_directory(pkg_name)
    pkg_prefix = get_package_prefix(pkg_name)
    
    # Exportar rutas de modelos a Gazebo (NO tocar GAZEBO_RESOURCE_PATH para no romper los shaders de Gazebo)
    env_gazebo_model_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=os.path.join(pkg_prefix, 'share')
    )
    
    # Ruta del archivo de mundo y resolución dinámica de la ruta del heightmap y mallas del camión
    world_src = os.path.join(pkg_share, 'worlds', 'pala_mina.world')
    heightmap_img = os.path.join(pkg_share, 'materials', 'textures', 'heightmap_mina.png')
    camion_dir = os.path.join(pkg_share, 'meshes', 'camion')
    
    try:
        with open(world_src, 'r') as f:
            world_content = f.read()
        
        # Sustituye la ruta del heightmap por la ruta absoluta local en la máquina actual
        world_content_local = re.sub(
            r'<uri>.*heightmap_mina\.png</uri>',
            f'<uri>file://{heightmap_img}</uri>',
            world_content
        )
        # Sustituye cualquier malla de camión por su ruta absoluta local
        world_content_local = re.sub(
            r'<uri>.*meshes/camion/([^<]+)</uri>',
            f'<uri>file://{camion_dir}/\\1</uri>',
            world_content_local
        )
        world_file = os.path.join(pkg_share, 'worlds', 'pala_mina_runtime.world')
        with open(world_file, 'w') as f:
            f.write(world_content_local)
    except Exception as e:
        print(f"[WARN] Error al resolver ruta local de mundo, usando original: {e}")
        world_file = world_src

    # Procesar URDF/Xacro con colores amarillo y negro
    xacro_file = os.path.join(pkg_share, 'urdf', 'pala_electromecanica.xacro')
    doc = xacro.parse(open(xacro_file))
    xacro.process_doc(doc)
    # Sanitizar XML eliminando comentarios para evitar errores en rcl argument parser
    clean_xml = re.sub(r'<!--.*?-->', '', doc.toxml(), flags=re.DOTALL)
    robot_description = {'robot_description': clean_xml}

    # Nodos de publicación de estado del robot
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': True}]
    )

    # Spawn de la pala minera en Gazebo
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'pala_minera', '-z', '0.01'],
        output='screen'
    )

    # Controladores de ROS 2 usando spawner estándar de controller_manager
    load_joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager-timeout', '60'],
        output='screen'
    )

    load_effort_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['effort_controller', '--controller-manager-timeout', '60'],
        output='screen'
    )

    # Nodo de cinemática y visualización dinámica del cable de levante (actualiza y reaparece cada 0.16s)
    node_cable = Node(
        package='pala_electromecanica_description',
        executable='cable_node.py',
        output='screen'
    )

    return LaunchDescription([
        env_gazebo_model_path,
        # Lanzamiento de Gazebo con el mundo de mina a cielo abierto
        ExecuteProcess(
            cmd=['gazebo', '--verbose', world_file, '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so'],
            output='screen'
        ),
        node_robot_state_publisher,
        spawn_entity,
        RegisterEventHandler(event_handler=OnProcessExit(target_action=spawn_entity, on_exit=[load_joint_state_broadcaster])),
        RegisterEventHandler(event_handler=OnProcessExit(target_action=load_joint_state_broadcaster, on_exit=[load_effort_controller, node_cable])),
    ])
