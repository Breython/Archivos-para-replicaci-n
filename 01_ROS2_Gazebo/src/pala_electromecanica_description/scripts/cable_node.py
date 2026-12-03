#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Nodo de Cinemática y Visualización Dinámica del Cable de Levante (Hoist Cable)
Pala Electromecánica Minera 1390T

Mejoras visuales y cinemáticas:
1. Publicamos en tiempo real el ángulo alpha_1 y la longitud del cable hacia Simulink.
2. Delimitamos los extremos:
   - Extremo inferior: candado del balde (pos_candado).
   - Extremo superior: poleas de la pluma (P_polea).
   - Evitamos prolongar el cable más allá de la polea.
3. Reducimos el parpadeo mediante doble búfer y seguimiento continuo:
   - Actualizamos la orientación y posición de la entidad activa a alta frecuencia (30 Hz) vía /set_entity_state.
   - Cuando la longitud varía, generamos la nueva entidad antes de retirar la anterior
     (Doble Búfer A/B). Con este procedimiento buscamos mantener la continuidad visual del cable.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
import numpy as np
from gazebo_msgs.srv import SpawnEntity, DeleteEntity, SetEntityState
from rclpy.executors import ExternalShutdownException

def get_quaternion_from_axis_angle(axis, angle):
    norm = np.linalg.norm(axis)
    if norm < 1e-9:
        return [0.0, 0.0, 0.0, 1.0]
    axis = axis / norm
    s = np.sin(angle / 2.0)
    return [axis[0] * s, axis[1] * s, axis[2] * s, np.cos(angle / 2.0)]

def make_cable_sdf(length, name):
    return f"""<?xml version="1.0" ?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <visual name="visual">
        <geometry>
          <cylinder>
            <radius>0.035</radius>
            <length>{length:.4f}</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.08 0.08 0.08 1</ambient>
          <diffuse>0.12 0.12 0.12 1</diffuse>
          <specular>0.4 0.4 0.4 1</specular>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""

class AnguloCableNode(Node):
    def __init__(self):
        super().__init__('angulo_cable_node')
        
        # Nos suscribimos a los estados articulares y publicamos señales para Simulink
        self.sub = self.create_subscription(JointState, '/joint_states', self.cb_joints, 10)
        self.pub_phi = self.create_publisher(Float64, '/pala/angulo_cable', 10)
        self.pub_len = self.create_publisher(Float64, '/pala/longitud_cable', 10)

        # Definimos la geometría cinemática de la pala en el marco caceta_link_1
        self.P_polea  = np.array([-17.565, 0.030, 16.513])  # Ubicamos el centro de las poleas de la pluma
        self.P_pivote = np.array([-10.150, 0.032,  8.170])  # Ubicamos el shipper shaft o pivote r2
        self.P_d1_0   = np.array([  0.796, -0.131, 0.403])  # Definimos el origen relativo de d1
        self.u_d1     = np.array([ 0.6994,  0.000, 0.7147]) # Definimos el vector unitario de avance del mango
        self.P_bail   = np.array([ -8.500,  0.000, -6.500]) # Ubicamos el enganche del balde

        # Almacenamos las variables del estado más reciente
        self.latest_pos_candado = None
        self.latest_v_cable = None
        self.latest_center = None
        self.latest_q = None
        self.latest_L_cable = None

        # Creamos los clientes de servicios de Gazebo
        self.spawn_client = self.create_client(SpawnEntity, '/spawn_entity')
        self.delete_client = self.create_client(DeleteEntity, '/delete_entity')
        self.set_state_client = self.create_client(SetEntityState, '/set_entity_state')

        # Utilizamos doble búfer para reducir el parpadeo
        self.buf_names = ["cable_visual_A", "cable_visual_B"]
        self.active_idx = 0
        self.rendered_len = None
        self.is_swapping = False
        self.first_spawn = True

        # Actualizamos la postura continuamente a 30 Hz
        self.timer_pose = self.create_timer(1.0 / 30.0, self.update_pose)

        # Comprobamos el cambio de longitud cada 0.16 s para intercambiar las entidades
        self.timer_length = self.create_timer(0.16, self.check_length_update)

        self.get_logger().info("Nodo de cable iniciado: Doble Búfer Anti-Parpadeo activo (0.16s / 30Hz).")

    def update_pose(self):
        if self.first_spawn or self.latest_center is None or self.latest_q is None:
            return
        if not self.set_state_client.service_is_ready():
            return

        active_name = self.buf_names[self.active_idx]
        req = SetEntityState.Request()
        req.state.name = active_name
        req.state.reference_frame = "pala_minera::caceta_link_1"
        req.state.pose.position.x = float(self.latest_center[0])
        req.state.pose.position.y = float(self.latest_center[1])
        req.state.pose.position.z = float(self.latest_center[2])
        req.state.pose.orientation.x = float(self.latest_q[0])
        req.state.pose.orientation.y = float(self.latest_q[1])
        req.state.pose.orientation.z = float(self.latest_q[2])
        req.state.pose.orientation.w = float(self.latest_q[3])
        self.set_state_client.call_async(req)

    def check_length_update(self):
        if self.latest_L_cable is None or self.latest_center is None or self.latest_q is None:
            return
        if self.is_swapping:
            return
        if not self.spawn_client.service_is_ready() or not self.delete_client.service_is_ready():
            return

        if self.first_spawn:
            self.first_spawn = False
            self.spawn_initial()
            return

        # Conservamos el cilindro actual si la longitud cambia menos de 2 cm
        if self.rendered_len is not None and abs(self.latest_L_cable - self.rendered_len) < 0.02:
            return

        # Intercambiamos las entidades mediante doble búfer
        self.swap_buffer()

    def spawn_initial(self):
        self.is_swapping = True
        name = self.buf_names[self.active_idx]
        L = self.latest_L_cable
        center = self.latest_center
        q = self.latest_q
        sdf_xml = make_cable_sdf(L, name)

        req = SpawnEntity.Request()
        req.name = name
        req.xml = sdf_xml
        req.reference_frame = "pala_minera::caceta_link_1"
        req.initial_pose.position.x = float(center[0])
        req.initial_pose.position.y = float(center[1])
        req.initial_pose.position.z = float(center[2])
        req.initial_pose.orientation.x = float(q[0])
        req.initial_pose.orientation.y = float(q[1])
        req.initial_pose.orientation.z = float(q[2])
        req.initial_pose.orientation.w = float(q[3])

        future = self.spawn_client.call_async(req)
        def on_done(f):
            try:
                _ = f.result()
            except Exception as e:
                self.get_logger().warn(f"Aviso en spawn_initial: {e}")
            finally:
                self.rendered_len = L
                self.is_swapping = False
        future.add_done_callback(on_done)

    def swap_buffer(self):
        self.is_swapping = True
        next_idx = 1 - self.active_idx
        next_name = self.buf_names[next_idx]
        old_name = self.buf_names[self.active_idx]
        L = self.latest_L_cable
        center = self.latest_center
        q = self.latest_q
        sdf_xml = make_cable_sdf(L, next_name)

        req_spawn = SpawnEntity.Request()
        req_spawn.name = next_name
        req_spawn.xml = sdf_xml
        req_spawn.reference_frame = "pala_minera::caceta_link_1"
        req_spawn.initial_pose.position.x = float(center[0])
        req_spawn.initial_pose.position.y = float(center[1])
        req_spawn.initial_pose.position.z = float(center[2])
        req_spawn.initial_pose.orientation.x = float(q[0])
        req_spawn.initial_pose.orientation.y = float(q[1])
        req_spawn.initial_pose.orientation.z = float(q[2])
        req_spawn.initial_pose.orientation.w = float(q[3])

        # Paso 1: insertamos el cable nuevo mientras mantenemos visible el anterior
        future_spawn = self.spawn_client.call_async(req_spawn)
        future_spawn.add_done_callback(lambda f: self.on_next_spawned(f, old_name, next_idx, L))

    def on_next_spawned(self, future, old_name, next_idx, L):
        try:
            _ = future.result()
            # Comprobamos que el cable nuevo ya existe en la escena
            self.active_idx = next_idx
            self.rendered_len = L

            # Paso 2: retiramos el modelo previo después de insertar el nuevo
            req_del = DeleteEntity.Request()
            req_del.name = old_name
            fut_del = self.delete_client.call_async(req_del)
            fut_del.add_done_callback(self.on_delete_old_done)
        except Exception as e:
            self.get_logger().error(f"Error en on_next_spawned: {e}")
            self.is_swapping = False

    def on_delete_old_done(self, future):
        try:
            _ = future.result()
        except Exception as e:
            pass
        finally:
            self.is_swapping = False

    def cb_joints(self, msg):
        try:
            if 'r2' not in msg.name or 'd1' not in msg.name:
                return

            r2 = msg.position[msg.name.index('r2')]
            d1 = msg.position[msg.name.index('d1')]

            # Calculamos la matriz de rotación de elevación alrededor de Y
            Ry = np.array([[np.cos(r2), 0, np.sin(r2)],
                           [0, 1, 0],
                           [-np.sin(r2), 0, np.cos(r2)]])

            u_mango = Ry @ self.u_d1
            pos_candado = self.P_pivote + Ry @ (self.P_d1_0 + d1 * self.u_d1 + self.P_bail)
            v_cable = self.P_polea - pos_candado
            L_cable = float(np.linalg.norm(v_cable))

            if L_cable < 0.5:
                return

            # Calculamos el ángulo alpha_1 entre mango y cable para Simulink
            cos_phi = np.clip(np.dot(u_mango, v_cable) / L_cable, -1.0, 1.0)
            phi = float(np.arccos(cos_phi))

            self.pub_phi.publish(Float64(data=phi))
            self.pub_len.publish(Float64(data=L_cable))

            # Calculamos el centro geométrico y la orientación del cable
            v_norm = v_cable / L_cable
            center = pos_candado + (v_cable / 2.0)

            z_axis = np.array([0.0, 0.0, 1.0])
            cross_prod = np.cross(z_axis, v_norm)
            norm_cross = np.linalg.norm(cross_prod)
            dot_prod = np.dot(z_axis, v_norm)

            if norm_cross < 1e-6:
                q = [0.0, 0.0, 0.0, 1.0] if dot_prod > 0 else [1.0, 0.0, 0.0, 0.0]
            else:
                axis = cross_prod / norm_cross
                angle = np.arccos(np.clip(dot_prod, -1.0, 1.0))
                q = get_quaternion_from_axis_angle(axis, angle)

            self.latest_pos_candado = pos_candado
            self.latest_v_cable = v_cable
            self.latest_center = center
            self.latest_q = q
            self.latest_L_cable = L_cable

        except Exception as e:
            self.get_logger().error(f"Error en cb_joints: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = AnguloCableNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
