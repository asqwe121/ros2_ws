# 파일: tb3_security_system/nodes/simple_navigator.py

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

import tf2_ros
import rclpy.time


def quat_to_yaw(x, y, z, w):
    """쿼터니언 -> yaw(라디안)"""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class SimpleNavigator(Node):
    def __init__(self):
        super().__init__('simple_navigator')

        # === 파라미터 ===
        self.declare_parameter('linear_speed', 0.15)
        self.declare_parameter('angular_speed', 0.8)
        self.declare_parameter('pos_tolerance', 0.15)        # 위치 허용 오차(m)
        self.declare_parameter('yaw_tolerance_deg', 10.0)    # 각도 허용 오차(도)
        self.declare_parameter('front_angle_deg', 40.0)      # 정면으로 보는 각도(도)
        self.declare_parameter('obstacle_distance', 0.40)    # 회피 시작 거리(m)
        self.declare_parameter('critical_distance', 0.25)    # 너무 가까운 거리(m)

        # 좌표계 관련 파라미터 (기본: map / base_footprint)
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')

        self.linear_speed = float(self.get_parameter('linear_speed').value)
        self.angular_speed = float(self.get_parameter('angular_speed').value)
        self.pos_tolerance = float(self.get_parameter('pos_tolerance').value)
        self.yaw_tolerance = math.radians(
            float(self.get_parameter('yaw_tolerance_deg').value)
        )
        self.front_angle = math.radians(
            float(self.get_parameter('front_angle_deg').value)
        )
        self.obstacle_distance = float(self.get_parameter('obstacle_distance').value)
        self.critical_distance = float(self.get_parameter('critical_distance').value)

        self.global_frame = str(self.get_parameter('global_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)

        # === TF 버퍼/리스너: map → base_footprint ===
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # === 상태 변수 ===
        # 현재 goal
        self.has_goal = False
        self.goal_x = 0.0
        self.goal_y = 0.0
        self.goal_yaw = 0.0

        # 현재 위치 (map 기준)
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0

        # HOME 위치 (처음 위치 저장)
        self.home_initialized = False
        self.home_x = 0.0
        self.home_y = 0.0
        self.home_yaw = 0.0

        self.last_scan = None

        # 회피 상태: NONE / TURN / ARC / BACK_OFF
        self.avoid_state = 'NONE'
        self.avoid_clear_count = 0
        self.avoid_clear_needed = 5  # N번 연속 깨끗하면 회피 해제

        # === 통신 설정 ===
        # cmd_goal: GUI나 다른 노드에서 map 기준으로 날려주는 goal
        self.cmd_goal_sub = self.create_subscription(
            PoseStamped, 'cmd_goal', self.goal_callback, 10
        )

        # laser
        self.scan_sub = self.create_subscription(
            LaserScan, 'scan', self.scan_callback, 10
        )

        # 네비 취소
        self.nav_cancel_sub = self.create_subscription(
            Bool, 'nav_cancel', self.nav_cancel_callback, 10
        )

        # 수동 제어 입력 (goal 없을 때만 통과)
        self.manual_sub = self.create_subscription(
            Twist, 'cmd_vel_manual', self.manual_cmd_callback, 10
        )

        # ✅ 고수준 명령 (GUI에서 "RETURN_HOME" 등 보냄)
        self.high_level_cmd_sub = self.create_subscription(
            String, 'high_level_cmd', self.high_level_cmd_callback, 10
        )

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.goal_reached_pub = self.create_publisher(Bool, 'goal_reached', 10)

        self.timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info(
            f'SimpleNavigator started (global_frame={self.global_frame}, '
            f'base_frame={self.base_frame})'
        )

    # ---------------------------
    # 콜백
    # ---------------------------
    def goal_callback(self, msg: PoseStamped):
        # goal이 들어온 frame 확인 (기본: map)
        frame = msg.header.frame_id
        if frame and frame != self.global_frame:
            self.get_logger().warn(
                f'Received goal in frame "{frame}", but global_frame is "{self.global_frame}". '
                f'좌표계가 다르면 이상한 데로 갈 수 있습니다.'
            )

        self.goal_x = msg.pose.position.x
        self.goal_y = msg.pose.position.y
        q = msg.pose.orientation
        self.goal_yaw = quat_to_yaw(q.x, q.y, q.z, q.w)

        self.has_goal = True
        self.avoid_state = 'NONE'
        self.avoid_clear_count = 0

        self.get_logger().info(
            f'New goal (frame={frame or self.global_frame}): '
            f'x={self.goal_x:.2f}, y={self.goal_y:.2f}, '
            f'yaw={math.degrees(self.goal_yaw):.1f}deg'
        )

    def scan_callback(self, msg: LaserScan):
        self.last_scan = msg

    def nav_cancel_callback(self, msg: Bool):
        if msg.data:
            self.get_logger().info('Navigation canceled by external request')
            self.has_goal = False
            self.avoid_state = 'NONE'
            self.avoid_clear_count = 0
            self.publish_stop()

    def manual_cmd_callback(self, msg: Twist):
        # 목표가 없을 때만 수동 제어를 그대로 /cmd_vel로 전달
        if not self.has_goal:
            self.cmd_vel_pub.publish(msg)

    def high_level_cmd_callback(self, msg: String):
        """
        GUI에서 보내는 high_level_cmd 처리.
        예: 'RETURN_HOME' → 시작 위치(HOME)로 복귀.
        """
        cmd = msg.data.strip().upper()
        if cmd == 'RETURN_HOME':
            if not self.home_initialized:
                self.get_logger().warn(
                    'HOME 위치가 아직 초기화되지 않았습니다. '
                    'TF(map->base)가 한번이라도 성공해야 HOME을 저장할 수 있습니다.'
                )
                return

            self.goal_x = self.home_x
            self.goal_y = self.home_y
            self.goal_yaw = self.home_yaw
            self.has_goal = True
            self.avoid_state = 'NONE'
            self.avoid_clear_count = 0

            self.get_logger().info(
                f'RETURN_HOME 명령 수신 → HOME으로 복귀: '
                f'x={self.home_x:.2f}, y={self.home_y:.2f}, '
                f'yaw={math.degrees(self.home_yaw):.1f}deg'
            )

    # ---------------------------
    # 유틸
    # ---------------------------
    def publish_stop(self):
        twist = Twist()
        self.cmd_vel_pub.publish(twist)

    def update_current_pose_from_tf(self) -> bool:
        """
        TF(global_frame -> base_frame)를 이용해서 현재 위치/자세를 가져온다.
        global_frame, base_frame 기준.
        """
        try:
            trans = self.tf_buffer.lookup_transform(
                self.global_frame,          # target_frame (예: map)
                self.base_frame,            # source_frame (예: base_footprint)
                rclpy.time.Time()           # latest
            )
        except (tf2_ros.LookupException,
                tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            # 너무 시끄럽지 않게 debug 레벨로
            self.get_logger().debug(
                f'TF transform {self.global_frame} -> {self.base_frame} not ready yet'
            )
            return False

        self.current_x = trans.transform.translation.x
        self.current_y = trans.transform.translation.y
        q = trans.transform.rotation
        self.current_yaw = quat_to_yaw(q.x, q.y, q.z, q.w)

        # ✅ 첫 TF가 성공한 순간, 그 위치를 HOME으로 저장
        if not self.home_initialized:
            self.home_x = self.current_x
            self.home_y = self.current_y
            self.home_yaw = self.current_yaw
            self.home_initialized = True
            self.get_logger().info(
                f'HOME 위치 초기화 완료: '
                f'x={self.home_x:.2f}, y={self.home_y:.2f}, '
                f'yaw={math.degrees(self.home_yaw):.1f}deg'
            )

        return True

    def check_front_obstacle(self):
        """
        정면(0 또는 2π 근처)에서 가장 가까운 거리만 본다.
        angle_min ~ angle_max 범위에서 front_angle 범위 체크.
        """
        if self.last_scan is None:
            return False, float('inf')

        scan = self.last_scan
        angle_min = scan.angle_min
        angle_inc = scan.angle_increment
        ranges = scan.ranges

        front_min = float('inf')
        for i, r in enumerate(ranges):
            angle = angle_min + i * angle_inc
            if math.isinf(r) or math.isnan(r):
                continue

            # 정면 조건: angle < front_angle or angle > 2π - front_angle
            if angle < self.front_angle or angle > (2.0 * math.pi - self.front_angle):
                if r < front_min:
                    front_min = r

        return (front_min < self.obstacle_distance), front_min

    @staticmethod
    def normalize_angle(a: float) -> float:
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    # ---------------------------
    # 메인 제어 루프
    # ---------------------------
    def control_loop(self):
        # 목표가 없으면 자동 제어 안 함
        if not self.has_goal:
            return

        # 현재 위치를 TF(global_frame -> base_frame)에서 가져오기
        if not self.update_current_pose_from_tf():
            # 아직 TF가 준비 안 되어 있으면 다음 루프에 다시 시도
            return

        dx = self.goal_x - self.current_x
        dy = self.goal_y - self.current_y
        dist = math.hypot(dx, dy)

        # 위치/각도 오차
        pos_ok = dist < self.pos_tolerance
        yaw_error = self.normalize_angle(self.goal_yaw - self.current_yaw)
        yaw_ok = abs(yaw_error) < self.yaw_tolerance

        # 1) 진짜 도착
        if pos_ok and yaw_ok:
            self.publish_stop()
            self.has_goal = False
            self.avoid_state = 'NONE'
            self.avoid_clear_count = 0

            msg = Bool()
            msg.data = True
            self.goal_reached_pub.publish(msg)

            self.get_logger().info(
                f'Goal reached (dist={dist:.3f}, yaw_err={math.degrees(yaw_error):.1f}deg)'
            )
            return

        twist = Twist()

        # 2) 위치는 거의 맞는데 yaw만 남은 경우 → 제자리에서 정렬
        if pos_ok and not yaw_ok and self.avoid_state == 'NONE':
            twist.linear.x = 0.0
            twist.angular.z = self.angular_speed if yaw_error > 0.0 else -self.angular_speed
            self.cmd_vel_pub.publish(twist)
            return

        # 3) 정면 장애물 체크
        obstacle, front_min = self.check_front_obstacle()

        # 너무 가까우면 BACK_OFF
        if obstacle and front_min < self.critical_distance:
            self.avoid_state = 'BACK_OFF'
            self.avoid_clear_count = 0

        # 적당히 가까우면 TURN → ARC
        elif obstacle and self.avoid_state == 'NONE':
            self.avoid_state = 'TURN'
            self.avoid_clear_count = 0
            self.get_logger().info(f'Obstacle detected at {front_min:.2f} m, start TURN')

        # 장애물이 안 보이면 회피 종료 카운트
        if not obstacle and self.avoid_state in ['TURN', 'ARC']:
            self.avoid_clear_count += 1
            if self.avoid_clear_count >= self.avoid_clear_needed:
                self.get_logger().info('Obstacle cleared, stop avoidance')
                self.avoid_state = 'NONE'
                self.avoid_clear_count = 0

        # 4) 회피 상태별 동작
        if self.avoid_state == 'BACK_OFF':
            twist.linear.x = -0.05
            twist.angular.z = self.angular_speed
            self.cmd_vel_pub.publish(twist)

            if front_min > self.critical_distance * 1.5:
                self.avoid_state = 'TURN'
            return

        if self.avoid_state == 'TURN':
            twist.linear.x = 0.0
            twist.angular.z = self.angular_speed
            self.cmd_vel_pub.publish(twist)

            if not obstacle or front_min > self.obstacle_distance * 1.3:
                self.avoid_state = 'ARC'
                self.get_logger().info('Switch TURN -> ARC')
            return

        if self.avoid_state == 'ARC':
            twist.linear.x = 0.08
            twist.angular.z = self.angular_speed * 0.6
            self.cmd_vel_pub.publish(twist)
            return

        # 5) 회피 상태가 아니면 목표 방향으로 정상 이동
        target_yaw = math.atan2(dy, dx)
        heading_error = self.normalize_angle(target_yaw - self.current_yaw)

        if abs(heading_error) > math.radians(25.0):
            twist.linear.x = 0.0
            twist.angular.z = self.angular_speed if heading_error > 0.0 else -self.angular_speed
        else:
            twist.linear.x = self.linear_speed
            twist.angular.z = 0.7 * heading_error

        self.cmd_vel_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = SimpleNavigator()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
