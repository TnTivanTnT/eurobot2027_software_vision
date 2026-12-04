"""Contrato de topics compartido por el control autónomo y la teleoperación.

``RobotInterface`` encapsula los mismos topics que usa ``eurobot_software_xbox``
para que el código de estrategia no duplique la plumbing de ROS 2:

* Publica: ``/cmd_vel``, ``/actuator_cont/joint_trajectory``,
  ``/motor_rot_cont/joint_trajectory`` y ``/suction_cmd``.
* Suscribe: ``/odom``, ``/scan``, ``/joint_states`` y ``/suction_state``.

Tanto en simulación como en el robot real se usa exactamente la misma interfaz.
"""

import math

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class RobotInterface:
    """Acceso de alto nivel a los actuadores y sensores del robot."""

    def __init__(
        self,
        node,
        elevator_joint='elevator_joint',
        head_joint='motor_head_joint',
        elevator_min=0.0,
        elevator_max=0.38,
        head_min=-math.pi / 2.0,
        head_max=math.pi / 2.0,
    ):
        self._node = node
        self.elevator_joint = elevator_joint
        self.head_joint = head_joint
        self.elevator_min = elevator_min
        self.elevator_max = elevator_max
        self.head_min = head_min
        self.head_max = head_max

        # Estado de los sensores (se actualiza en los callbacks).
        self.odom = None
        self.scan = None
        self.joint_positions = {}
        self.suction_active = False

        # Comandos hacia los controladores (mismo contrato que la teleop).
        self._cmd_vel_pub = node.create_publisher(Twist, '/cmd_vel', 10)
        self._elevator_pub = node.create_publisher(
            JointTrajectory, '/actuator_cont/joint_trajectory', 10
        )
        self._head_pub = node.create_publisher(
            JointTrajectory, '/motor_rot_cont/joint_trajectory', 10
        )
        self._suction_pub = node.create_publisher(Bool, '/suction_cmd', 10)

        # Sensores compartidos.
        node.create_subscription(Odometry, '/odom', self._on_odom, 10)
        node.create_subscription(LaserScan, '/scan', self._on_scan, 10)
        node.create_subscription(JointState, '/joint_states', self._on_joint_state, 10)
        node.create_subscription(Bool, '/suction_state', self._on_suction_state, 10)

    # ------------------------------------------------------------------
    # Callbacks de sensores
    # ------------------------------------------------------------------
    def _on_odom(self, msg):
        self.odom = msg

    def _on_scan(self, msg):
        self.scan = msg

    def _on_joint_state(self, msg):
        for name, position in zip(msg.name, msg.position):
            self.joint_positions[name] = position

    def _on_suction_state(self, msg):
        self.suction_active = msg.data

    # ------------------------------------------------------------------
    # Comandos de movimiento
    # ------------------------------------------------------------------
    def move(self, linear_x, angular_z):
        """Publica una velocidad en ``/cmd_vel``."""
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.angular.z = float(angular_z)
        self._cmd_vel_pub.publish(msg)

    def stop(self):
        """Detiene el robot (velocidad cero)."""
        self.move(0.0, 0.0)

    # ------------------------------------------------------------------
    # Comandos de actuador
    # ------------------------------------------------------------------
    def _publish_joint_trajectory(self, publisher, joint_name, position, duration_sec):
        msg = JointTrajectory()
        # stamp = 0 significa "empieza ahora" para el JointTrajectoryController.
        # Evita el desajuste entre reloj de pared y /clock en simulación.
        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec = 0
        msg.joint_names = [joint_name]

        point = JointTrajectoryPoint()
        point.positions = [float(position)]
        point.time_from_start = Duration(sec=int(duration_sec), nanosec=0)
        msg.points = [point]

        publisher.publish(msg)

    def set_elevator(self, position, duration_sec=1.0):
        """Mueve el carro prismático a ``position`` (m), con límites."""
        position = max(self.elevator_min, min(self.elevator_max, float(position)))
        self._publish_joint_trajectory(
            self._elevator_pub, self.elevator_joint, position, duration_sec
        )

    def set_head_rotation(self, position, duration_sec=1.0):
        """Gira el cabezal a ``position`` (rad), con límites."""
        position = max(self.head_min, min(self.head_max, float(position)))
        self._publish_joint_trajectory(
            self._head_pub, self.head_joint, position, duration_sec
        )

    # ------------------------------------------------------------------
    # Ventosa
    # ------------------------------------------------------------------
    def set_suction(self, active):
        """Solicita activar/desactivar la ventosa."""
        msg = Bool()
        msg.data = bool(active)
        self._suction_pub.publish(msg)

    # ------------------------------------------------------------------
    # Utilidades de sensores
    # ------------------------------------------------------------------
    def front_min_distance(self, half_angle=0.35):
        """Distancia mínima (m) en el sector frontal del lidar.

        Devuelve ``inf`` si no hay lecturas válidas o todavía no hay ``/scan``.
        """
        if self.scan is None:
            return math.inf

        ranges = self.scan.ranges
        if not ranges:
            return math.inf

        angle = self.scan.angle_min
        best = math.inf

        for distance in ranges:
            # Solo el sector frontal [-half_angle, +half_angle].
            if -half_angle <= angle <= half_angle:
                if math.isfinite(distance) and self.scan.range_min < distance < self.scan.range_max:
                    best = min(best, distance)
            if angle > half_angle:
                break
            angle += self.scan.angle_increment

        return best
