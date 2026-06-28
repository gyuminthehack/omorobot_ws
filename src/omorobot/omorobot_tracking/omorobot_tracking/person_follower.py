import math
import rclpy
from rclpy.node import Node

from sensor_msgs.msg import CameraInfo, LaserScan
from geometry_msgs.msg import Point, Twist


class PersonFollower(Node):
    """
    APF(인공 포텐셜 필드) 기반 사람 추종 노드
    - [핵심 보완] 사람의 다리를 장애물로 착각하여 회피하는 현상 방지
    - 카메라 또는 라이다가 0.8m 이내의 사람을 감지하면 회피보다 '정지'를 최우선으로 수행
    - 후진 완전 금지
    """

    def __init__(self):
        super().__init__('person_follower')

        # ── 추종 파라미터 ─────────────────────────────────────────────
        self.declare_parameter('target_depth',     0.8)   # 정지 기준 거리 [m]
        self.declare_parameter('goal_update_hz',   10.0)  # 제어 주기 [Hz]
        self.declare_parameter('stop_timeout',     1.0)   # 미감지 정지 대기 [s]

        # ── 제어 게인 ────────────────────────────────────────────────
        self.declare_parameter('k_att',            0.8)   # 인력 게인 (사람에게 다가가는 힘)
        self.declare_parameter('k_yaw',            1.2)   # 회전 게인
        self.declare_parameter('k_rep',            0.15)  # 척력 게인 (장애물을 피하는 힘)
        self.declare_parameter('obs_radius',       0.4)   # 장애물 감지 반경 [m]
        self.declare_parameter('lidar_offset_deg', 0.0)   # 라이다 장착 각도 보정 [deg]

        # ── 속도 제한 ────────────────────────────────────────────────
        self.declare_parameter('max_v',            0.3)   # 최대 선속도 [m/s]
        self.declare_parameter('max_w',            0.8)   # 최대 각속도 [rad/s]

        self.target_depth     = self.get_parameter('target_depth').value
        self.goal_update_hz   = self.get_parameter('goal_update_hz').value
        self.stop_timeout     = self.get_parameter('stop_timeout').value
        
        self.k_att            = self.get_parameter('k_att').value
        self.k_yaw            = self.get_parameter('k_yaw').value
        self.k_rep            = self.get_parameter('k_rep').value
        self.obs_radius       = self.get_parameter('obs_radius').value
        self.lidar_offset_rad = math.radians(self.get_parameter('lidar_offset_deg').value)
        self.max_v            = self.get_parameter('max_v').value
        self.max_w            = self.get_parameter('max_w').value

        # ── 상태 변수 ─────────────────────────────────────────────────
        self.fx                 = None
        self.latest_x_offset    = 0.0
        self.latest_depth       = 0.0
        self.latest_detected    = False
        self.last_detected_time = self.get_clock().now()
        self.latest_scan        = None

        # ── ROS 인터페이스 ────────────────────────────────────────────
        self.sub_info  = self.create_subscription(CameraInfo, '/camera/color/camera_info', self.cb_camera_info, 10)
        self.sub_human = self.create_subscription(Point,      '/human_pos',                self.cb_human_pos,   10)
        self.sub_scan  = self.create_subscription(LaserScan,  '/scan',                     self.cb_scan,        10)
        self.pub_cmd   = self.create_publisher(Twist, '/follower_cmd', 10)
        self.timer     = self.create_timer(1.0 / self.goal_update_hz, self.update_control)

        self.get_logger().info('PersonFollower started | 사람을 장애물로 착각하지 않는 스마트 회피 적용')

    # ──────────────────────────────────────────────────────────────────
    def cb_camera_info(self, msg: CameraInfo):
        if self.fx is None:
            self.fx = msg.k[0]

    def cb_human_pos(self, msg: Point):
        self.latest_x_offset = msg.x
        self.latest_depth    = msg.z
        if msg.x == 0.0 and msg.z == 0.0:
            self.latest_detected = False
        else:
            self.latest_detected    = True
            self.last_detected_time = self.get_clock().now()

    def cb_scan(self, msg: LaserScan):
        self.latest_scan = msg

    def stop_robot(self):
        """로봇의 이동 및 회전을 완벽하게 멈춥니다."""
        self.pub_cmd.publish(Twist())

    # ──────────────────────────────────────────────────────────────────
    def update_control(self):
        if self.fx is None:
            return

        # 1. 미감지 또는 타임아웃 → 정지
        elapsed = (self.get_clock().now() - self.last_detected_time).nanoseconds * 1e-9
        if elapsed > self.stop_timeout or not self.latest_detected:
            self.stop_robot()
            return

        depth    = self.latest_depth
        x_offset = self.latest_x_offset

        # 사람의 각도 (시야 정중앙 기준)
        person_angle = math.atan2(x_offset, self.fx)

        # ── [카메라 기준 정지] 사람이 0.8m 이내면 우선 정지 ─────────────────
        if depth <= self.target_depth:
            self.stop_robot()
            return

        # ── 인력 계산 (사람 방향으로 다가감) ───────────────────────────
        person_x = depth * math.cos(person_angle)
        person_y = -(depth * math.sin(person_angle))

        error_dist = depth - self.target_depth
        f_att_v = self.k_att * error_dist
        f_att_w = self.k_yaw * math.atan2(person_y, person_x)

        # ── 척력 계산 (진짜 장애물만 회피) ─────────────────────────────
        f_rep_x = 0.0
        f_rep_y = 0.0

        if self.latest_scan is not None:
            angle_min = self.latest_scan.angle_min
            angle_inc = self.latest_scan.angle_increment
            
            # 카메라(0.8m)와 회피(0.6m) 중 더 먼 거리를 감지 기준으로 설정
            check_radius = max(self.target_depth, self.obs_radius)

            for i, r in enumerate(self.latest_scan.ranges):
                if r <= 0.05 or math.isinf(r) or math.isnan(r):
                    continue
                if r > check_radius:
                    continue

                scan_angle = angle_min + i * angle_inc + self.lidar_offset_rad
                scan_angle = (scan_angle + math.pi) % (2.0 * math.pi) - math.pi

                if abs(scan_angle) > (math.pi / 2.0):
                    continue

                # [핵심 판별] 이 라이다 포인트가 사람 방향(±20도)에 있는가?
                # ±0.35 라디안(약 20도) 이내면 사람의 몸/다리로 간주합니다.
                angle_diff = abs((scan_angle - person_angle + math.pi) % (2.0 * math.pi) - math.pi)
                is_person = (angle_diff < 0.35)

                if is_person:
                    # [우선순위 1] 사람의 다리가 0.8m 이내로 들어왔다면 즉각 정지! (회피 금지)
                    if r <= self.target_depth:
                        self.stop_robot()
                        # self.get_logger().info('라이다: 0.8m 이내 사람 다리 감지. 정지!')
                        return
                    # 0.8m 밖의 다리는 피하지 않고 그냥 무시합니다.
                else:
                    # [우선순위 2] 사람이 아닌 진짜 벽이나 장애물일 때만 회피(척력) 작동
                    if r <= self.obs_radius:
                        magnitude = self.k_rep * (1.0/r - 1.0/self.obs_radius) / (r * r)
                        magnitude = min(magnitude, 2.0)

                        f_rep_x -= magnitude * math.cos(scan_angle)
                        f_rep_y -= magnitude * math.sin(scan_angle)

        # ── 속도 합성 ────────────────────────────────────────────────
        cmd_v = f_att_v + f_rep_x
        cmd_w = f_att_w + f_rep_y * 1.5

        # 절대 후진 금지
        cmd_v = max(0.0, min(self.max_v, cmd_v))
        cmd_w = max(-self.max_w, min(self.max_w, cmd_w))

        twist = Twist()
        twist.linear.x  = float(cmd_v)
        twist.angular.z = float(cmd_w)
        self.pub_cmd.publish(twist)


# ──────────────────────────────────────────────────────────────────────
def main(args=None):
    rclpy.init(args=args)
    node = PersonFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()