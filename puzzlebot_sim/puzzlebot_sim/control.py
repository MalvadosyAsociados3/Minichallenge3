"""
PARTE 3 - CONTROL

Controlador proporcional que lee los parametros del YAML:
  k_linear, k_angular, max_linear_vel, max_angular_vel,
  yaw_tolerance, position_tolerance, stabilize_time, control_rate.

Estrategia: rotate-then-drive
  1. Si el error angular es grande (> yaw_tolerance), gira en el lugar.
  2. Si esta alineado, avanza con correccion angular proporcional.
  3. Cuando esta dentro de position_tolerance por stabilize_time segundos,
     publica goal_reached y se detiene.

Subscribe:
  /odom          (nav_msgs/Odometry)
  /current_goal  (geometry_msgs/PoseStamped)

Publica:
  /cmd_vel       (geometry_msgs/Twist)
  /goal_reached  (std_msgs/Empty)
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from rclpy.qos import (
    qos_profile_sensor_data,
    QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy,
)
from time import sleep
import numpy as np


class Controller(Node):
    def __init__(self):
        super().__init__("control_node")

        # --- Parameters from YAML ---
        self.declare_parameter('max_linear_vel', 0.2)
        self.declare_parameter('max_angular_vel', 1.0)
        self.declare_parameter('k_linear', 0.9)
        self.declare_parameter('k_angular', 5.0)
        self.declare_parameter('yaw_tolerance', 0.05)
        self.declare_parameter('position_tolerance', 0.08)
        self.declare_parameter('stabilize_time', 0.5)
        self.declare_parameter('control_rate', 20.0)

        self.max_v = float(self.get_parameter('max_linear_vel').value)
        self.max_w = float(self.get_parameter('max_angular_vel').value)
        self.k_lin = float(self.get_parameter('k_linear').value)
        self.k_ang = float(self.get_parameter('k_angular').value)
        self.yaw_tol = float(self.get_parameter('yaw_tolerance').value)
        self.pos_tol = float(self.get_parameter('position_tolerance').value)
        self.stabilizeTime = float(self.get_parameter('stabilize_time').value)
        rate = float(self.get_parameter('control_rate').value)

        # --- Subscribers ---
        self.odomSub = self.create_subscription(
            Odometry, "odom", self.odomCB, qos_profile_sensor_data)

        latched_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.goalSub = self.create_subscription(
            PoseStamped, "current_goal", self.goalCB, latched_qos)

        # --- Publishers ---
        self.velPub = self.create_publisher(Twist, "cmd_vel", 10)
        self.goalFlagPub = self.create_publisher(Empty, "goal_reached", 10)

        # --- Robot state ---
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        # --- Goals ---
        self.goalReached = False
        self.xGoal = None
        self.yGoal = None
        self.inTolSince = None

        # --- Timer ---
        self.timer = self.create_timer(1.0 / rate, self.timerCB)

        self.get_logger().info(
            f'Control iniciado: k_lin={self.k_lin}, k_ang={self.k_ang}, '
            f'max_v={self.max_v}, max_w={self.max_w}, pos_tol={self.pos_tol}'
        )

    # --- Callbacks ---
    def odomCB(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        sinyCosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosyCosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.theta = np.arctan2(sinyCosp, cosyCosp)

    def goalCB(self, msg):
        newX = msg.pose.position.x
        newY = msg.pose.position.y

        if self.xGoal is not None:
            d = np.hypot(newX - self.xGoal, newY - self.yGoal)
            if d < self.pos_tol:
                return

        self.xGoal, self.yGoal = newX, newY
        self.goalReached = False
        self.inTolSince = None
        self.get_logger().info(f'Nuevo goal: ({newX:.2f}, {newY:.2f})')

    def timerCB(self):
        if self.xGoal is None:
            return

        dx = self.xGoal - self.x
        dy = self.yGoal - self.y
        dist = np.hypot(dx, dy)
        desired = np.arctan2(dy, dx)
        eAng = np.arctan2(np.sin(desired - self.theta),
                          np.cos(desired - self.theta))

        # Check if within tolerance
        if dist < self.pos_tol:
            now = self.get_clock().now().nanoseconds * 1e-9
            if self.inTolSince is None:
                self.inTolSince = now
            elif (now - self.inTolSince) >= self.stabilizeTime:
                if not self.goalReached:
                    self.goalReached = True
                    self.goalFlagPub.publish(Empty())
                    self.get_logger().info(
                        f'Goal alcanzado: ({self.xGoal:.2f}, {self.yGoal:.2f})')
                self.velPub.publish(Twist())
                return
            self.velPub.publish(Twist())
            return

        self.inTolSince = None
        self.goalReached = False

        # Rotate-then-drive: if angular error is large, rotate in place
        if abs(eAng) > self.yaw_tol * 4:
            v = 0.0
            w = float(np.clip(self.k_ang * eAng, -self.max_w, self.max_w))
        else:
            v = float(np.clip(self.k_lin * dist, 0.0, self.max_v))
            w = float(np.clip(self.k_ang * eAng, -self.max_w, self.max_w))

        msg = Twist()
        msg.linear.x = v
        msg.angular.z = w
        self.velPub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Controller()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stopMsg = Twist()
        node.velPub.publish(stopMsg)
        sleep(0.1)
        if rclpy.ok():
            rclpy.shutdown()
        node.destroy_node()


if __name__ == '__main__':
    main()
