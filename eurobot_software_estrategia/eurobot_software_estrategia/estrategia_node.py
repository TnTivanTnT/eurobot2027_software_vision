"""Nodo de estrategia autónoma base para Eurobot 2027.

Este paquete nace como punto de partida del control autónomo. Usa el mismo
contrato de topics que ``eurobot_software_xbox`` (a través de
``RobotInterface``) para que cualquier comportamiento que se añada funcione
igual en simulación y en el robot real.

La primera estrategia implementada es deliberadamente simple y segura:
- Se activa/desactiva con ``/estrategia/start`` (``std_msgs/Bool``).
- Avanza hasta detectar un obstáculo frontal con el lidar.
- Gira en el sitio hasta despejar el frente y vuelve a avanzar.
- Publica su estado en ``/estrategia/state`` (``std_msgs/String``).

Las estrategias de competición (búsqueda de cajas, centrado con ArUco,
transporte, etc.) se añadirán sobre esta base.
"""

import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

from eurobot_software_estrategia.robot_interface import RobotInterface


class EstrategiaNode(Node):
    ESTADO_ESPERANDO = 'ESPERANDO'
    ESTADO_AVANZANDO = 'AVANZANDO'
    ESTADO_GIRANDO = 'GIRANDO'

    def __init__(self):
        super().__init__('estrategia_node')

        # Parámetros configurables.
        self.control_rate = float(self.declare_parameter('control_rate', 20.0).value)
        self.linear_speed = float(self.declare_parameter('linear_speed', 0.20).value)
        self.angular_speed = float(self.declare_parameter('angular_speed', 0.80).value)
        self.stop_distance = float(self.declare_parameter('stop_distance', 0.45).value)
        self.front_angle = float(self.declare_parameter('front_angle', 0.35).value)
        self.auto_start = bool(self.declare_parameter('auto_start', False).value)

        elevator_min = float(self.declare_parameter('elevator_min', 0.0).value)
        elevator_max = float(self.declare_parameter('elevator_max', 0.38).value)
        head_min = float(self.declare_parameter('head_min', -math.pi / 2.0).value)
        head_max = float(self.declare_parameter('head_max', math.pi / 2.0).value)

        self.robot = RobotInterface(
            self,
            elevator_min=elevator_min,
            elevator_max=elevator_max,
            head_min=head_min,
            head_max=head_max,
        )

        # Estado de la máquina de estados.
        self.estado = self.ESTADO_ESPERANDO
        self.enabled = self.auto_start
        self.turn_sign = 1.0

        self.state_pub = self.create_publisher(String, '/estrategia/state', 10)
        self.create_subscription(Bool, '/estrategia/start', self._on_start, 10)

        self.create_timer(1.0 / max(self.control_rate, 1.0), self._control_loop)

        self.get_logger().info(
            'Estrategia iniciada en %s (auto_start=%s)'
            % (self.estado, self.auto_start)
        )

    def _on_start(self, msg):
        """Activa o desactiva la estrategia."""
        self.enabled = bool(msg.data)
        if not self.enabled:
            self.estado = self.ESTADO_ESPERANDO
            self.robot.stop()
            self.get_logger().info('Estrategia detenida')
        else:
            self.get_logger().info('Estrategia activada')

    def _control_loop(self):
        if not self.enabled:
            self.estado = self.ESTADO_ESPERANDO
            self.robot.stop()
            self._publish_state()
            return

        obstacle_distance = self.robot.front_min_distance(self.front_angle)
        has_obstacle = obstacle_distance < self.stop_distance

        if self.estado == self.ESTADO_ESPERANDO:
            self.estado = self.ESTADO_AVANZANDO

        if self.estado == self.ESTADO_AVANZANDO:
            if has_obstacle:
                self.robot.stop()
                self.estado = self.ESTADO_GIRANDO
                self.get_logger().info(
                    'Obstáculo a %.2f m: girando' % obstacle_distance
                )
            else:
                self.robot.move(self.linear_speed, 0.0)

        elif self.estado == self.ESTADO_GIRANDO:
            if has_obstacle:
                self.robot.move(0.0, self.angular_speed * self.turn_sign)
            else:
                self.estado = self.ESTADO_AVANZANDO

        self._publish_state()

    def _publish_state(self):
        msg = String()
        msg.data = self.estado
        self.state_pub.publish(msg)

    def shutdown(self):
        """Detiene el robot de forma segura."""
        self.robot.stop()


def main(args=None):
    rclpy.init(args=args)
    node = EstrategiaNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
