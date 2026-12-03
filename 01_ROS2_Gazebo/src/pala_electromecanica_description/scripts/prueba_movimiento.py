#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Script de Demostración y Prueba de Movimiento de la Pala Electromecánica
========================================================================
Publicamos esfuerzos en /effort_controller/commands y leemos /joint_states
para mover las articulaciones:
  - r1: Giro de la caceta (revoluta)
  - d1: Empuje/avance de la cuchara (prismática)
  - r2: Elevación del soporte (revoluta)
"""

import time
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState

class PalaTestController(Node):
    def __init__(self):
        super().__init__('pala_test_controller')
        self.pub = self.create_publisher(Float64MultiArray, '/effort_controller/commands', 10)
        self.sub = self.create_subscription(JointState, '/joint_states', self.joint_callback, 10)
        
        self.pos = {'r1': 0.0, 'd1': 0.0, 'r2': 0.0}
        self.vel = {'r1': 0.0, 'd1': 0.0, 'r2': 0.0}
        self.ready = False
        
        # Definimos las ganancias PD para el seguimiento de posición en simulación
        self.kp = {'r1': 2.5e6, 'd1': 1.8e6, 'r2': 3.0e6}
        self.kd = {'r1': 4.0e5, 'd1': 3.0e5, 'r2': 5.0e5}
        
        self.timer = self.create_timer(0.02, self.control_loop) # Ejecutamos el lazo a 50 Hz
        self.t_start = time.time()
        self.get_logger().info("=== Nodo de Prueba de Movimiento Iniciado ===")
        self.get_logger().info("Esperando estados de /joint_states...")

    def joint_callback(self, msg: JointState):
        try:
            for i, name in enumerate(msg.name):
                if name in self.pos:
                    self.pos[name] = msg.position[i]
                    if len(msg.velocity) > i:
                        self.vel[name] = msg.velocity[i]
            self.ready = True
        except Exception:
            pass

    def control_loop(self):
        if not self.ready:
            return
        
        t = time.time() - self.t_start
        
        # Generamos trayectorias armónicas de demostración
        # Variamos r1 (giro) entre -0.6 y +0.6 rad
        target_r1 = 0.5 * math.sin(0.25 * t)
        
        # Variamos r2 (elevación) entre 0.0 y +0.45 rad
        target_r2 = 0.22 + 0.20 * math.sin(0.35 * t)
        
        # Variamos d1 (empuje) entre -2.5 y -0.5 m
        target_d1 = -1.5 + 1.0 * math.sin(0.30 * t)
        
        # Aplicamos el controlador PD por articulación
        e_r1 = target_r1 - self.pos['r1']
        u_r1 = self.kp['r1'] * e_r1 - self.kd['r1'] * self.vel['r1']
        
        e_d1 = target_d1 - self.pos['d1']
        u_d1 = self.kp['d1'] * e_d1 - self.kd['d1'] * self.vel['d1']
        
        e_r2 = target_r2 - self.pos['r2']
        u_r2 = self.kp['r2'] * e_r2 - self.kd['r2'] * self.vel['r2']
        
        # Limitamos los esfuerzos aplicados
        u_r1 = max(-2e7, min(2e7, u_r1))
        u_d1 = max(-2e7, min(2e7, u_d1))
        u_r2 = max(-3e7, min(3e7, u_r2))
        
        msg = Float64MultiArray()
        # Respetamos el orden de controller.yaml: r1, d1, r2
        msg.data = [float(u_r1), float(u_d1), float(u_r2)]
        self.pub.publish(msg)
        
        # Registramos información cada 2 segundos
        if int(t * 10) % 20 == 0:
            self.get_logger().info(
                f"[T={t:.1f}s] Pos: r1(giro)={self.pos['r1']:.2f} rad | "
                f"r2(soporte)={self.pos['r2']:.2f} rad | "
                f"d1(cuchara)={self.pos['d1']:.2f} m"
            )

def main(args=None):
    rclpy.init(args=args)
    node = PalaTestController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
