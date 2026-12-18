import csv
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import LaserScan
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode


class DroneMissionNode(Node):
    def __init__(self):
        super().__init__('drone_mission')

        # Параметри варіанта 39 (R11, v=0.8, margin=0.8, tol=0.20)
        self.declare_parameter('waypoints_dx', [4.6, 7.0, 8.2, 6.4, 4.6])
        self.declare_parameter('waypoints_dy', [-0.1, 1.4, 0.5, -1.1, -0.4])
        self.declare_parameter('max_speed', 0.8)
        self.declare_parameter('safety_margin', 0.8)
        self.declare_parameter('goal_tolerance', 0.20)
        self.declare_parameter('takeoff_altitude', 1.5)

        self.wp_dx = self.get_parameter('waypoints_dx').value
        self.wp_dy = self.get_parameter('waypoints_dy').value
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.safety_margin = float(self.get_parameter('safety_margin').value)
        self.goal_tol = float(self.get_parameter('goal_tolerance').value)
        self.takeoff_alt = float(self.get_parameter('takeoff_altitude').value)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.state = State()
        self.pose = PoseStamped()
        self.min_lidar_dist = float('inf')
        self.has_pose = False
        self.start_x = 0.0
        self.start_y = 0.0
        self.targets = []
        self.wp_index = 0
        self.phase = 'WAIT_FCU'
        self.mission_start_time = None
        self.total_dist = 0.0
        self.prev_x = None
        self.prev_y = None
        self.replans = 0

        self.create_subscription(State, '/state', self.state_cb, 10)
        self.create_subscription(PoseStamped, '/local_position/pose', self.pose_cb, qos)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos)

        self.vel_pub = self.create_publisher(Twist, '/setpoint_velocity/cmd_vel_unstamped', 10)

        self.set_mode_cli = self.create_client(SetMode, '/set_mode')
        self.arm_cli = self.create_client(CommandBool, '/cmd/arming')
        self.takeoff_cli = self.create_client(CommandTOL, '/cmd/takeoff')

        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info(f'Mission node started | v_max={self.max_speed} m/s | margin={self.safety_margin} m')

    def state_cb(self, msg: State):
        self.state = msg

    def pose_cb(self, msg: PoseStamped):
        self.pose = msg
        x = msg.pose.position.x
        y = msg.pose.position.y
        if self.prev_x is not None:
            self.total_dist += math.hypot(x - self.prev_x, y - self.prev_y)
        self.prev_x, self.prev_y = x, y
        self.has_pose = True

    def scan_cb(self, msg: LaserScan):
        valid = [r for r in msg.ranges if msg.range_min < r < msg.range_max]
        if valid:
            self.min_lidar_dist = min(valid)

    def publish_vel(self, vx: float, vy: float, vz: float = 0.0):
        t = Twist()
        t.linear.x = float(vx)
        t.linear.y = float(vy)
        t.linear.z = float(vz)
        self.vel_pub.publish(t)

    def set_mode(self, mode: str):
        req = SetMode.Request()
        req.custom_mode = mode
        self.set_mode_cli.call_async(req)

    def arm(self, value: bool):
        req = CommandBool.Request()
        req.value = value
        self.arm_cli.call_async(req)

    def takeoff(self, alt: float):
        req = CommandTOL.Request()
        req.altitude = float(alt)
        self.takeoff_cli.call_async(req)

    def save_log(self):
        duration = time.time() - self.mission_start_time if self.mission_start_time else 0.0
        log_file = f'mission_v{self.max_speed}.csv'
        with open(log_file, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['max_speed', 'safety_margin', 'total_dist_m', 'duration_s', 'replans', 'min_lidar_m'])
            writer.writerow([self.max_speed, self.safety_margin, round(self.total_dist, 3), round(duration, 2), self.replans, round(self.min_lidar_dist, 3)])
        self.get_logger().info(f'Saved telemetry log to {log_file}')

    def control_loop(self):
        if self.phase == 'WAIT_FCU':
            if self.state.connected and self.has_pose:
                self.start_x = self.pose.pose.position.x
                self.start_y = self.pose.pose.position.y
                # Формула методички: x_target = x_0 - dx, y_target = y_0 - dy
                self.targets = [(self.start_x - dx, self.start_y - dy) for dx, dy in zip(self.wp_dx, self.wp_dy)]
                self.get_logger().info(f'Targets R11 initialized: {self.targets}')
                self.set_mode('GUIDED')
                self.phase = 'ARM'
            return

        if self.phase == 'ARM':
            if self.state.mode == 'GUIDED':
                if not self.state.armed:
                    self.arm(True)
                else:
                    self.takeoff(self.takeoff_alt)
                    self.mission_start_time = time.time()
                    self.phase = 'TAKEOFF'
            return

        if self.phase == 'TAKEOFF':
            if self.pose.pose.position.z >= self.takeoff_alt * 0.85:
                self.get_logger().info('Takeoff complete. Moving to waypoints...')
                self.phase = 'NAVIGATE'
            return

        if self.phase == 'NAVIGATE':
            if self.wp_index >= len(self.targets):
                self.publish_vel(0.0, 0.0, 0.0)
                self.set_mode('LAND')
                self.save_log()
                self.phase = 'DONE'
                return

            # Зупинка перед близькою перешкодою за LiDAR
            if self.min_lidar_dist < self.safety_margin:
                self.publish_vel(0.0, 0.0, 0.0)
                self.replans += 1
                self.get_logger().warn(f'Obstacle at {self.min_lidar_dist:.2f} m! Holding...')
                return

            tx, ty = self.targets[self.wp_index]
            cx = self.pose.pose.position.x
            cy = self.pose.pose.position.y
            dx, dy = tx - cx, ty - cy
            dist = math.hypot(dx, dy)

            if dist <= self.goal_tol:
                self.publish_vel(0.0, 0.0, 0.0)
                self.get_logger().info(f'Reached WP {self.wp_index + 1}/{len(self.targets)} (err={dist:.3f} m)')
                self.wp_index += 1
                return

            speed = min(self.max_speed, max(0.15, dist * 0.8))
            self.publish_vel(speed * dx / dist, speed * dy / dist, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = DroneMissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_vel(0.0, 0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
