"""
PARTE 3 - CONTROL
Nodo de control que recibe setpoints (via parametros) y genera /cmd_vel para
que el robot siga una trayectoria (triangulo, cuadrado, etc.).

Maquina de estados:
  IDLE       -> esperando primera odometria
  TURN       -> gira en el sitio hasta alinearse con el waypoint (solo w)
  STABILIZE  -> publica Twist cero y espera 'stabilize_time' antes de continuar
  MOVE       -> avanza recto hacia el waypoint (solo v, z=0) para que los
                segmentos salgan rectos en RViz
  NEXT       -> avanza de waypoint (loopea si corresponde)
  DONE       -> trayectoria completada; publica Twist cero


"""

import math
import signal
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import SetParametersResult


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
    NEXT = 'NEXT'
    DONE = 'DONE'

    def __init__(self):
        super().__init__('control')

        # --- Trayectoria ---
        self.declare_parameter('waypoints_x', [1.0, 0.5, 0.0])
        self.declare_parameter('waypoints_y', [0.0, 0.866, 0.0])
        self.declare_parameter('loop_trajectory', True)

        # --- Ganancias y limites ---
        self.declare_parameter('max_linear_vel', 0.2)
        self.declare_parameter('max_angular_vel', 1.0)
        self.declare_parameter('k_linear', 0.9)
        self.declare_parameter('k_angular', 5.0)

        # --- Tolerancias y temporizacion ---
        self.declare_parameter('yaw_tolerance', 0.05)       # rad
        self.declare_parameter('position_tolerance', 0.08)  # m
        self.declare_parameter('stabilize_time', 0.5)       # s
        self.declare_parameter('control_rate', 20.0)        # Hz

        self._wx_raw = list(self.get_parameter('waypoints_x').value)
        self._wy_raw = list(self.get_parameter('waypoints_y').value)
        if len(self._wx_raw) != len(self._wy_raw) or len(self._wx_raw) == 0:
            self.get_logger().error('waypoints_x y waypoints_y deben tener mismo tamano (>0).')
            self.waypoints = []
        else:
            self.waypoints = [(float(a), float(b)) for a, b in zip(self._wx_raw, self._wy_raw)]

        self.loop = bool(self.get_parameter('loop_trajectory').value)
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
        self.state = self.IDLE
        self.wp_idx = 0
        self.stab_elapsed = 0.0
        self.state_after_stab = self.MOVE

        # --- QoS ---
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        path_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', qos)
        self.goal_pub = self.create_publisher(PoseStamped, 'current_goal', qos)
        self.path_pub = self.create_publisher(Path, 'planned_path', path_qos)
        self.odom_sub = self.create_subscription(Odometry, 'odom', self.odom_cb, qos)

        self.publish_planned_path()
        self.timer = self.create_timer(self.dt, self.step)

        # Callback para aceptar cambios de parametros en caliente
        # (p.ej. ros2 param load /control pentagon_params.yaml)
        self.add_on_set_parameters_callback(self._on_set_params)

        signal.signal(signal.SIGINT, self._on_sigint)

        self.get_logger().info(
            f'Control iniciado con {len(self.waypoints)} waypoints, loop={self.loop}'
        )

    # ---------- Callback de parametros: actualizar trayectoria en caliente ----------
    def _on_set_params(self, params):
        new_wx = list(self._wx_raw)
        new_wy = list(self._wy_raw)
        new_loop = self.loop
        for p in params:
            if p.name == 'waypoints_x':
                new_wx = list(p.value)
            elif p.name == 'waypoints_y':
                new_wy = list(p.value)
            elif p.name == 'loop_trajectory':
                new_loop = bool(p.value)

        self._wx_raw = new_wx
        self._wy_raw = new_wy
        self.loop = new_loop

     
        if len(new_wx) == len(new_wy) and len(new_wx) > 0:
            self.waypoints = [(float(a), float(b)) for a, b in zip(new_wx, new_wy)]
            self.wp_idx = 0
            self.state = self.TURN if self.got_odom else self.IDLE
            self.publish_planned_path()
            self.get_logger().info(
                f'Trayectoria actualizada ({len(self.waypoints)} waypoints, loop={self.loop}).'
            )
        return SetParametersResult(successful=True)

    
    def _on_sigint(self, signum, frame):
        self.get_logger().info('SIGINT recibido, deteniendo robot.')
        try:
            self.cmd_pub.publish(Twist())
        except Exception:
            pass
        rclpy.try_shutdown()
        sys.exit(0)

    def publish_planned_path(self):
        path = Path()
        path.header.frame_id = 'odom'
        path.header.stamp = self.get_clock().now().to_msg()
        for wx, wy in self.waypoints:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = wx
            ps.pose.position.y = wy
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        if self.loop and self.waypoints:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = self.waypoints[0][0]
            ps.pose.position.y = self.waypoints[0][1]
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.path_pub.publish(path)

    def odom_cb(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = quat_to_yaw(q.w, q.x, q.y, q.z)
        self.got_odom = True

    def clamp(self, val, limit):
        return max(-limit, min(limit, val))

    # ---------- Controladores parciales ----------
    def _current_goal_errors(self):
        gx, gy = self.waypoints[self.wp_idx]
        dx = gx - self.x
        dy = gy - self.y
        dist = math.hypot(dx, dy)
        yaw_goal = math.atan2(dy, dx)
        yaw_err = normalize_angle(yaw_goal - self.yaw)
        return gx, gy, dist, yaw_err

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

    def publish_goal_marker(self, gx, gy):
        gp = PoseStamped()
        gp.header.stamp = self.get_clock().now().to_msg()
        gp.header.frame_id = 'odom'
        gp.pose.position.x = float(gx)
        gp.pose.position.y = float(gy)
        gp.pose.orientation.w = 1.0
        self.goal_pub.publish(gp)

    # ---------- Maquina de estados ----------
    def step(self):
        if not self.waypoints:
            return

        if self.state == self.IDLE:
            self.publish_stop()
            if self.got_odom:
                self.state = self.TURN
                self.get_logger().info(f'Iniciando con waypoint 0 de {len(self.waypoints)}.')
            return

        if self.state == self.DONE:
            self.publish_stop()
            return

        if self.state == self.STABILIZE:
            self.publish_stop()
            self.stab_elapsed += self.dt
            if self.stab_elapsed >= self.stab_t:
                self.stab_elapsed = 0.0
                self.state = self.state_after_stab
            return

        if self.state == self.NEXT:
            self.wp_idx += 1
            if self.wp_idx >= len(self.waypoints):
                if self.loop:
                    self.wp_idx = 0
                    self.get_logger().info('Reiniciando trayectoria (loop).')
                else:
                    self.state = self.DONE
                    self.get_logger().info('Trayectoria completada.')
                    return
            self.state = self.TURN
            return

        gx, gy, dist, yaw_err = self._current_goal_errors()
        self.publish_goal_marker(gx, gy)

        if self.state == self.TURN:
            if abs(yaw_err) < self.yaw_tol:
                self.get_logger().info(
                    f'WP{self.wp_idx} orientado ({math.degrees(self.yaw):.1f} deg), avanzando.'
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
                    f'WP{self.wp_idx} alcanzado en ({self.x:.2f}, {self.y:.2f}).'
                )
                self.state_after_stab = self.NEXT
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
