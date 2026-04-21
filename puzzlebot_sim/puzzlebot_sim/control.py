"""
PARTE 3 - CONTROL
Controlador "go-to-goal" puro. Recibe un goal unico por tópico desde el nodo
point_generator y genera /cmd_vel para alcanzarlo. Cuando llega, publica
/goal_reached para que point_generator avance al siguiente waypoint.

Maquina de estados:
  IDLE       -> esperando odometria y/o goal
  TURN       -> gira en el sitio (solo w) hasta alinearse con el goal
  STABILIZE  -> publica Twist cero y espera 'stabilize_time'
  MOVE       -> avanza recto hacia el goal (solo v, z=0)
  DONE_LEG   -> confirma al generador y vuelve a IDLE

Subscribe:
  /odom         (nav_msgs/Odometry)
  /current_goal (geometry_msgs/PoseStamped)  - viene de point_generator

Publica:
  /cmd_vel      (geometry_msgs/Twist)
  /goal_reached (std_msgs/Empty)             - confirmacion al point_generator
"""

import math
import signal
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Empty


def quat_to_yaw(qw: float, qx: float, qy: float, qz: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class Control(Node):

    IDLE = 'IDLE'
    TURN = 'TURN'
    STABILIZE = 'STABILIZE'
    MOVE = 'MOVE'
    DONE_LEG = 'DONE_LEG'

    def __init__(self):
        super().__init__('control')

        # --- Ganancias y limites ---
        self.declare_parameter('max_linear_vel', 0.2)
        self.declare_parameter('max_angular_vel', 1.0)
        self.declare_parameter('k_linear', 0.9)
        self.declare_parameter('k_angular', 5.0)

        # --- Tolerancias y temporizacion ---
        self.declare_parameter('yaw_tolerance', 0.05)
        self.declare_parameter('position_tolerance', 0.08)
        self.declare_parameter('stabilize_time', 0.5)
        self.declare_parameter('control_rate', 20.0)

        self.max_v = float(self.get_parameter('max_linear_vel').value)
        self.max_w = float(self.get_parameter('max_angular_vel').value)
        self.kv = float(self.get_parameter('k_linear').value)
        self.kw = float(self.get_parameter('k_angular').value)
        self.yaw_tol = float(self.get_parameter('yaw_tolerance').value)
        self.pos_tol = float(self.get_parameter('position_tolerance').value)
        self.stab_t = float(self.get_parameter('stabilize_time').value)
        self.dt = 1.0 / float(self.get_parameter('control_rate').value)

        # --- Estado ---
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.got_odom = False
        self.goal = None        # (gx, gy) o None
        self.state = self.IDLE
        self.stab_elapsed = 0.0
        self.state_after_stab = self.MOVE

        # --- QoS ---
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        latched = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', qos)
        self.reached_pub = self.create_publisher(Empty, 'goal_reached', qos)

        self.odom_sub = self.create_subscription(Odometry, 'odom', self.odom_cb, qos)
        self.goal_sub = self.create_subscription(
            PoseStamped, 'current_goal', self.goal_cb, latched
        )

        self.timer = self.create_timer(self.dt, self.step)
        signal.signal(signal.SIGINT, self._on_sigint)

        self.get_logger().info('Control iniciado, esperando /odom y /current_goal.')

    def _on_sigint(self, signum, frame):
        self.get_logger().info('SIGINT recibido, deteniendo robot.')
        try:
            self.cmd_pub.publish(Twist())
        except Exception:
            pass
        rclpy.try_shutdown()
        sys.exit(0)

    def odom_cb(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = quat_to_yaw(q.w, q.x, q.y, q.z)
        self.got_odom = True

    def goal_cb(self, msg: PoseStamped):
        new_goal = (float(msg.pose.position.x), float(msg.pose.position.y))
        # Solo reinicia el maniobrado si es un goal diferente
        if self.goal is None or (
            abs(self.goal[0] - new_goal[0]) > 1e-6
            or abs(self.goal[1] - new_goal[1]) > 1e-6
        ):
            self.goal = new_goal
            self.stab_elapsed = 0.0
            if self.got_odom:
                self.state = self.TURN
                self.get_logger().info(
                    f'Nuevo goal ({new_goal[0]:.2f}, {new_goal[1]:.2f}); empezando TURN.'
                )
            else:
                self.state = self.IDLE

    def clamp(self, val, limit):
        return max(-limit, min(limit, val))

    def control_angular(self, yaw_err: float):
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = self.clamp(self.kw * yaw_err, self.max_w)
        self.cmd_pub.publish(cmd)

    def control_linear(self, dist: float):
        cmd = Twist()
        cmd.linear.x = self.clamp(self.kv * dist, self.max_v)
        cmd.angular.z = 0.0
        self.cmd_pub.publish(cmd)

    def publish_stop(self):
        self.cmd_pub.publish(Twist())

    def step(self):
        # IDLE: esperar odom y goal
        if self.state == self.IDLE:
            self.publish_stop()
            if self.got_odom and self.goal is not None:
                self.state = self.TURN
            return

        # STABILIZE: pausa breve con velocidad cero
        if self.state == self.STABILIZE:
            self.publish_stop()
            self.stab_elapsed += self.dt
            if self.stab_elapsed >= self.stab_t:
                self.stab_elapsed = 0.0
                self.state = self.state_after_stab
            return

        # DONE_LEG: notifica y vuelve a IDLE
        if self.state == self.DONE_LEG:
            self.publish_stop()
            self.reached_pub.publish(Empty())
            self.goal = None
            self.state = self.IDLE
            return

        # Sin goal, nada que hacer
        if self.goal is None:
            self.publish_stop()
            self.state = self.IDLE
            return

        gx, gy = self.goal
        dx = gx - self.x
        dy = gy - self.y
        dist = math.hypot(dx, dy)
        yaw_goal = math.atan2(dy, dx)
        yaw_err = normalize_angle(yaw_goal - self.yaw)

        if self.state == self.TURN:
            if abs(yaw_err) < self.yaw_tol:
                self.get_logger().info(
                    f'Orientado ({math.degrees(self.yaw):.1f} deg); avanzando.'
                )
                self.state_after_stab = self.MOVE
                self.state = self.STABILIZE
                self.publish_stop()
            else:
                self.control_angular(yaw_err)
            return

        if self.state == self.MOVE:
            if dist < self.pos_tol:
                self.get_logger().info(
                    f'Goal alcanzado en ({self.x:.2f}, {self.y:.2f}).'
                )
                self.state_after_stab = self.DONE_LEG
                self.state = self.STABILIZE
                self.publish_stop()
            else:
                self.control_linear(dist)
            return


def main(args=None):
    rclpy.init(args=args)
    node = Control()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.cmd_pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
