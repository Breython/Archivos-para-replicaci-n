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
    
    # Exportamos las rutas de modelos a Gazebo sin modificar GAZEBO_RESOURCE_PATH para preservar los shaders
    env_gazebo_model_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=os.path.join(pkg_prefix, 'share')
    )
    
    # Localizamos el mundo y resolvemos las rutas del heightmap y las mallas del camión
    world_src = os.path.join(pkg_share, 'worlds', 'pala_mina.world')
    heightmap_img = os.path.join(pkg_share, 'materials', 'textures', 'heightmap_mina.png')
    camion_dir = os.path.join(pkg_share, 'meshes', 'camion')
    
    try:
        with open(world_src, 'r') as f:
            world_content = f.read()
        
        # Sustituimos la ruta del heightmap por la ruta absoluta de la máquina actual
        world_content_local = re.sub(
            r'<uri>.*heightmap_mina\.png</uri>',
            f'<uri>file://{heightmap_img}</uri>',
            world_content
        )
        # Sustituimos las rutas de las mallas del camión por sus rutas absolutas locales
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

    # Procesamos el URDF/Xacro con los colores amarillo y negro
    xacro_file = os.path.join(pkg_share, 'urdf', 'pala_electromecanica.xacro')
    doc = xacro.parse(open(xacro_file))
    xacro.process_doc(doc)
    # Eliminamos los comentarios del XML para evitar errores en el analizador de argumentos de rcl
    clean_xml = re.sub(r'<!--.*?-->', '', doc.toxml(), flags=re.DOTALL)
    robot_description = {'robot_description': clean_xml}

    # Definimos los nodos de publicación del estado del robot
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': True}]
    )

    # Insertamos la pala minera en Gazebo
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'pala_minera', '-z', '0.01'],
        output='screen'
    )

    # Activamos los controladores ROS 2 con el spawner de controller_manager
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

    # Incluimos el nodo de cinemática y visualización del cable de levante, con comprobación de longitud cada 0.16 s
    node_cable = Node(
        package='pala_electromecanica_description',
        executable='cable_node.py',
        output='screen'
    )

    return LaunchDescription([
        env_gazebo_model_path,
        # Lanzamos Gazebo con el mundo de mina a cielo abierto
        ExecuteProcess(
            cmd=['gazebo', '--verbose', world_file, '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so'],
            output='screen'
        ),
        node_robot_state_publisher,
        spawn_entity,
        RegisterEventHandler(event_handler=OnProcessExit(target_action=spawn_entity, on_exit=[load_joint_state_broadcaster])),
        RegisterEventHandler(event_handler=OnProcessExit(target_action=load_joint_state_broadcaster, on_exit=[load_effort_controller, node_cable])),
    ])
