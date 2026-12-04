import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool


class SuctionController(Node):
    """Nodo de control de la ventosa para Eurobot 2027.

    Suscribe /suction_cmd (Bool) y activa/desactiva la unión entre
    la ventosa (suction_cup_link) y una caja en Gazebo.

    En simulación, el attach/detach se gestiona mediante servicios de Gazebo.
    En el robot real, este nodo actuaría sobre una electroválvula.
    """

    def __init__(self):
        super().__init__('suction_controller')

        # Estado actual de la ventosa
        self.suction_active = False
        self.caja_attachada = None

        # Suscriptor a /suction_cmd
        self.suction_sub = self.create_subscription(
            Bool,
            '/suction_cmd',
            self.suction_cmd_callback,
            10
        )

        # Publicador de estado de la ventosa
        self.suction_state_pub = self.create_publisher(
            Bool,
            '/suction_state',
            10
        )

        # Timer para publicar estado periódicamente (10 Hz)
        self.state_timer = self.create_timer(0.1, self.publish_state)

        self.get_logger().info("Nodo de control de ventosa iniciado")
        self.get_logger().info("Esperando comandos en /suction_cmd...")

    def suction_cmd_callback(self, msg: Bool):
        """Recibe comando de activar/desactivar la ventosa."""
        if msg.data and not self.suction_active:
            # Activar ventosa (attach)
            self.activate_suction()
        elif not msg.data and self.suction_active:
            # Desactivar ventosa (detach)
            self.deactivate_suction()

    def activate_suction(self):
        """Activa la ventosa: crea unión fija con la caja."""
        self.get_logger().info("Intentando activar ventosa (attach)...")

        # TODO: Llamar a servicios de Gazebo para crear joint entre
        # suction_cup_link y caja_X::link
        # Servicios típicos de Gazebo:
        #   /create_joint  (gazebo_msgs/srv/CreateJoint)
        #   /remove_joint  (gazebo_msgs/srv/DeleteJoint)
        #
        # En Gazebo Sim (Ignition) los nombres de servicio pueden variar.
        # Ajustar según la versión instalada.

        self.suction_active = True
        self.caja_attachada = "caja_detectada"  # Placeholder
        self.get_logger().info("Ventosa ACTIVADA")

    def deactivate_suction(self):
        """Desactiva la ventosa: elimina unión con la caja."""
        self.get_logger().info("Intentando desactivar ventosa (detach)...")

        # TODO: Llamar a servicio de Gazebo para eliminar joint

        self.suction_active = False
        self.caja_attachada = None
        self.get_logger().info("Ventosa DESACTIVADA")

    def publish_state(self):
        """Publica el estado actual de la ventosa."""
        msg = Bool()
        msg.data = self.suction_active
        self.suction_state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SuctionController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()