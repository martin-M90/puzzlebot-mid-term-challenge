#!/usr/bin/env python3

import rclpy
from rclpy import qos
from rclpy.node import Node
from geometry_msgs.msg import Pose2D, Twist
from std_msgs.msg import Bool, String
from puzzlebot_msgs.msg import GoalPose
import numpy as np


def wrap_to_pi(theta):
    result = np.fmod((theta + np.pi), (2 * np.pi))
    if result < 0:
        result += 2 * np.pi
    return result - np.pi


GIRANDO = 0
AVANZANDO = 1
LISTO = 2
SETTLING = 3
SETTLING_WP = 4


class ControllerNode(Node):

    def __init__(self):
        super().__init__('controller_node')

        self.declare_parameter('kp_v', 0.5013)
        self.declare_parameter('ki_v', 1.3311)
        self.declare_parameter('kd_v', 0.0)

        self.declare_parameter('kp_w', 0.4775)
        self.declare_parameter('ki_w', 1.2013)
        self.declare_parameter('kd_w', 0.0)

        # Más lento y estable
        self.declare_parameter('v_max', 0.12)
        self.declare_parameter('w_max', 0.13)

        self.declare_parameter('dist_tolerance', 0.10)
        self.declare_parameter('angle_tolerance', 0.05)

        self.declare_parameter('zona_frenado', 0.45)
        self.declare_parameter('ramp_rate', 0.25)

        # Corrección angular durante avance
        self.declare_parameter('corr_angular', 1.10)

        self.declare_parameter('zona_frenado_ang', 0.9)
        self.declare_parameter('w_min', 0.10)
        self.declare_parameter('omega_tol', 0.08)
        self.declare_parameter('settle_time', 0.5)
        self.declare_parameter('settle_time_wp', 0.30)

        self.x_goal = None
        self.y_goal = None
        self.goal_received = False
        self.goal_label = ''
        self.goal_is_final = False

        self.x_r = 0.0
        self.y_r = 0.0
        self.theta_r = 0.0
        self.pose_received = False

        self.integral_v = 0.0
        self.prev_ed = 0.0
        self.integral_w = 0.0
        self.prev_etheta = 0.0

        self.last_time = self.get_clock().now()

        self.state = LISTO
        self.done = False
        self.v_ramp = 0.0
        self.prev_theta_r = 0.0
        self.settle_timer = 0.0

        self.traffic_state = 'UNKNOWN'
        self.red_latched = False
        self.last_traffic_log = ''
        self.last_cmd_log = ''

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.reset_pub = self.create_publisher(Pose2D, '/reset_pose', 10)
        self.reached_pub = self.create_publisher(Bool, '/reached', 10)

        self.create_subscription(Pose2D, '/pose', self.pose_callback, qos.qos_profile_sensor_data)
        self.create_subscription(GoalPose, '/goal', self.goal_callback, 10)
        self.create_subscription(String, '/traffic_light_state', self.traffic_callback, 10)

        self.timer_period = 0.05
        self.timer = self.create_timer(self.timer_period, self.timer_cb)

        self.get_logger().info('ControllerNode PID + semaforo iniciado ✔')

    def pose_callback(self, msg):
        self.x_r = msg.x
        self.y_r = msg.y
        self.theta_r = msg.theta
        self.pose_received = True

    def goal_callback(self, msg):
        self.x_goal = msg.x
        self.y_goal = msg.y
        self.goal_label = msg.label
        self.goal_is_final = msg.is_final
        self.goal_received = True
        self.done = False
        self.state = GIRANDO
        self.reset_pid()

        self.get_logger().info(
            f'Nuevo goal recibido: {msg.label} ({msg.x:.2f}, {msg.y:.2f}) '
            f'{"[ULTIMO]" if msg.is_final else ""}'
        )

    def traffic_callback(self, msg):
        state = msg.data.upper().strip()

        if state not in ['RED', 'YELLOW', 'GREEN', 'UNKNOWN']:
            state = 'UNKNOWN'

        self.traffic_state = state

        if state == 'RED':
            self.red_latched = True
            robot_status = 'DETENIDO HASTA VERDE'

        elif state == 'GREEN':
            if self.red_latched:
                self.red_latched = False
                self.v_ramp = 0.0
                self.last_time = self.get_clock().now()
            robot_status = 'AVANZANDO NORMAL'

        elif state == 'YELLOW':
            robot_status = 'BAJANDO VELOCIDAD'

        else:
            robot_status = 'SIN SEMAFORO / CONTINUA'

        log_msg = f'SEMAFORO={state} | ROBOT={robot_status} | red_latched={self.red_latched}'

        if log_msg != self.last_traffic_log:
            self.get_logger().info(log_msg)
            self.last_traffic_log = log_msg

    def reset_pid(self):
        self.integral_v = 0.0
        self.prev_ed = 0.0
        self.integral_w = 0.0
        self.prev_etheta = 0.0
        self.last_time = self.get_clock().now()
        self.v_ramp = 0.0

    def publish_stop(self):
        cmd = Twist()
        self.cmd_pub.publish(cmd)

    def waypoint_reached(self):
        pose_correcta = Pose2D()
        pose_correcta.x = self.x_goal
        pose_correcta.y = self.y_goal
        pose_correcta.theta = self.theta_r
        self.reset_pub.publish(pose_correcta)

        reached_msg = Bool()
        reached_msg.data = True
        self.reached_pub.publish(reached_msg)

        self.get_logger().info(
            f'✔ {self.goal_label} alcanzado | pose corregida=({self.x_goal:.2f}, {self.y_goal:.2f})'
        )

        self.goal_received = False
        self.done = True

        if self.goal_is_final:
            self.get_logger().info('Trayectoria completa!')

    def compute_pid_v(self, e_d, dt, kp, ki, kd):
        P = kp * e_d

        if e_d > 0.05:
            self.integral_v += e_d * dt
            self.integral_v = float(np.clip(self.integral_v, -0.5, 0.5))

        I = ki * self.integral_v
        D = kd * (e_d - self.prev_ed) / dt if dt > 0.0 else 0.0
        self.prev_ed = e_d

        return P + I + D

    def compute_pid_w(self, e_theta, dt, kp, ki, kd):
        P = kp * e_theta

        if e_theta * self.prev_etheta < 0:
            self.integral_w = 0.0

        if abs(e_theta) > 0.02:
            self.integral_w += e_theta * dt
            self.integral_w = float(np.clip(self.integral_w, -0.35, 0.35))

        I = ki * self.integral_w
        D = kd * (e_theta - self.prev_etheta) / dt if dt > 0.0 else 0.0
        self.prev_etheta = e_theta

        return P + I + D

    def log_cmd_once(self, text):
        if text != self.last_cmd_log:
            self.get_logger().warn(text)
            self.last_cmd_log = text

    def timer_cb(self):
        if not self.pose_received:
            return

        if not self.goal_received or self.done:
            self.publish_stop()
            return

        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        self.last_time = current_time

        if dt <= 0.0:
            return

        if self.red_latched:
            self.publish_stop()
            self.v_ramp = 0.0
            self.last_time = self.get_clock().now()
            self.log_cmd_once('COMANDO: v=0.00 w=0.00 | DETENIDO POR ROJO')
            return

        if self.traffic_state == 'YELLOW':
            traffic_scale = 0.45
        else:
            traffic_scale = 1.0

        kp_v = self.get_parameter('kp_v').value
        ki_v = self.get_parameter('ki_v').value
        kd_v = self.get_parameter('kd_v').value
        kp_w = self.get_parameter('kp_w').value
        ki_w = self.get_parameter('ki_w').value
        kd_w = self.get_parameter('kd_w').value

        v_max = self.get_parameter('v_max').value
        w_max = self.get_parameter('w_max').value
        dist_tol = self.get_parameter('dist_tolerance').value
        angle_tol = self.get_parameter('angle_tolerance').value
        zona_frenado = self.get_parameter('zona_frenado').value
        ramp_rate = self.get_parameter('ramp_rate').value
        corr_angular = self.get_parameter('corr_angular').value
        zona_frenado_ang = self.get_parameter('zona_frenado_ang').value
        w_min = self.get_parameter('w_min').value
        omega_tol = self.get_parameter('omega_tol').value
        settle_time = self.get_parameter('settle_time').value
        settle_time_wp = self.get_parameter('settle_time_wp').value

        e_x = self.x_goal - self.x_r
        e_y = self.y_goal - self.y_r
        e_d = float(np.sqrt(e_x**2 + e_y**2))
        e_theta = wrap_to_pi(np.arctan2(e_y, e_x) - self.theta_r)

        d_theta = wrap_to_pi(self.theta_r - self.prev_theta_r)
        omega_est = d_theta / dt
        self.prev_theta_r = self.theta_r

        cmd = Twist()

        if self.state == GIRANDO:
            if abs(e_theta) < angle_tol and abs(omega_est) < omega_tol:
                self.get_logger().info(
                    f'✔ Orientado | e_theta={np.degrees(e_theta):.1f} deg → SETTLING'
                )
                self.state = SETTLING
                self.settle_timer = settle_time
                self.reset_pid()
                self.publish_stop()
                return

            W = self.compute_pid_w(e_theta, dt, kp_w, ki_w, kd_w)

            if abs(e_theta) < zona_frenado_ang:
                w_limite = w_max * (abs(e_theta) / zona_frenado_ang)
                w_limite = max(w_limite, w_min)
            else:
                w_limite = w_max

            W = float(np.clip(W, -w_limite, w_limite))

            cmd.linear.x = 0.0
            cmd.angular.z = W

            self.get_logger().info(
                f'GIRANDO | e_theta={np.degrees(e_theta):.1f}deg W={W:.3f} omega={omega_est:.3f}'
            )

        elif self.state == SETTLING:
            self.settle_timer -= dt
            self.publish_stop()

            if self.settle_timer <= 0.0 and abs(omega_est) < omega_tol:
                self.get_logger().info('✔ Estabilizado → AVANZANDO')
                self.state = AVANZANDO
                self.reset_pid()

            return

        elif self.state == AVANZANDO:
            if e_d < dist_tol:
                self.get_logger().info(
                    f'✔ {self.goal_label} alcanzado: x={self.x_r:.3f} y={self.y_r:.3f}'
                )
                self.publish_stop()
                self.state = SETTLING_WP
                self.settle_timer = settle_time_wp
                return

            V = self.compute_pid_v(e_d, dt, kp_v, ki_v, kd_v)

            if e_d < zona_frenado:
                v_limite = v_max * (e_d / zona_frenado)
                v_limite = max(v_limite, 0.04)
            else:
                v_limite = v_max

            self.v_ramp += ramp_rate * dt
            self.v_ramp = float(np.clip(self.v_ramp, 0.0, v_limite))
            V = float(np.clip(V, 0.0, self.v_ramp))

            # Corrección angular más fuerte durante avance
            W_corr = kp_w * corr_angular * e_theta
            W_corr = float(np.clip(W_corr, -0.28, 0.28))

            # Si va chueco, baja velocidad para dejar corregir
            abs_heading = abs(e_theta)

            if abs_heading > 0.35:
                heading_scale = 0.35
            elif abs_heading > 0.20:
                heading_scale = 0.55
            elif abs_heading > 0.10:
                heading_scale = 0.75
            else:
                heading_scale = 1.0

            cmd.linear.x = V * traffic_scale * heading_scale
            cmd.angular.z = W_corr * traffic_scale

            self.get_logger().info(
                f'AVANZANDO | SEM={self.traffic_state} | e_d={e_d:.3f} '
                f'e_theta={np.degrees(e_theta):.1f}deg | V={cmd.linear.x:.3f} '
                f'W={cmd.angular.z:.3f} | h_scale={heading_scale:.2f}'
            )

        elif self.state == SETTLING_WP:
            self.settle_timer -= dt
            self.publish_stop()

            if self.settle_timer <= 0.0 and abs(omega_est) < omega_tol:
                self.get_logger().info('✔ Detenido en WP → notificando')
                self.waypoint_reached()

            return

        elif self.state == LISTO:
            self.publish_stop()
            return

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ControllerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()