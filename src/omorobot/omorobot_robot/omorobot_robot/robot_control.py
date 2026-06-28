import os
import math
import time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster, TransformStamped
from sensor_msgs.msg import JointState
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from .packet_handler import PacketHandler


class RobotControl(Node):
    def __init__(self):
        super().__init__('robot_control')

        # ── 파라미터 선언 ──────────────────────────────────────────────
        self.declare_parameter('port.name',            '/dev/ttyMCU')
        self.declare_parameter('port.baudrate',         115200)
        self.declare_parameter('wheel.separation',      0.591)
        self.declare_parameter('wheel.radius',          0.11)
        self.declare_parameter('motor.gear_ratio',      15.0)
        self.declare_parameter('motor.max_lin_vel',     0.22)
        self.declare_parameter('motor.max_ang_vel',     1.0)
        self.declare_parameter('sensor.enc_pulse',      1000.0)
        self.declare_parameter('sensor.old_enc_pulse',    44.0)
        self.declare_parameter('sensor.new_enc_pulse',  1000.0)
        self.declare_parameter('sensor.use_imu',        False)

        # ── 파라미터 로드 ──────────────────────────────────────────────
        port             = self.get_parameter('port.name').value
        baudrate         = self.get_parameter('port.baudrate').value
        self.wheel_sep   = self.get_parameter('wheel.separation').value
        self.wheel_rad   = self.get_parameter('wheel.radius').value
        gear_ratio       = self.get_parameter('motor.gear_ratio').value
        self.max_lin_vel = self.get_parameter('motor.max_lin_vel').value
        self.max_ang_vel = self.get_parameter('motor.max_ang_vel').value
        self.use_imu     = self.get_parameter('sensor.use_imu').value

        robot_model = os.getenv('ROBOT_MODEL', 'R2MINI')
        motor_model = os.getenv('MOTOR_MODEL', 'NEW')
        self.print(f'ROBOT_MODEL: {robot_model}')
        self.print(f'MOTOR_MODEL: {motor_model}')

        if robot_model == 'R2MINI':
            enc_pulse = self.get_parameter(
                'sensor.new_enc_pulse' if motor_model == 'NEW'
                else 'sensor.old_enc_pulse'
            ).value
        else:
            enc_pulse = self.get_parameter('sensor.enc_pulse').value

        # ── 엔코더 → 거리 변환 계수 ───────────────────────────────────
        enc_per_wheel_rev   = enc_pulse * gear_ratio
        self.dist_per_pulse = (2.0 * math.pi * self.wheel_rad) / enc_per_wheel_rev

        # ── 점프 필터 기준 ─────────────────────────────────────────────
        # 타이머 주기(10ms) 동안 최대 이동 가능한 펄스 수
        # 여유 계수 5배 적용 (가속 구간 등 고려)
        timer_period_sec  = 0.01
        self.max_enc_delta = int(
            timer_period_sec * self.max_lin_vel / self.dist_per_pulse * 5.0
        )

        self.print(f'{"port.name":25} {port}')
        self.print(f'{"port.baudrate":25} {baudrate}')
        self.print(f'{"wheel.separation":25} {self.wheel_sep}')
        self.print(f'{"wheel.radius":25} {self.wheel_rad}')
        self.print(f'{"motor.gear_ratio":25} {gear_ratio}')
        self.print(f'{"motor.max_lin_vel":25} {self.max_lin_vel}')
        self.print(f'{"motor.max_ang_vel":25} {self.max_ang_vel}')
        self.print(f'{"sensor.enc_pulse":25} {enc_pulse}')
        self.print(f'{"enc_per_wheel_rev":25} {enc_per_wheel_rev}')
        self.print(f'{"dist_per_pulse (m)":25} {self.dist_per_pulse:.8f}')
        self.print(f'{"max_enc_delta":25} {self.max_enc_delta}')

        # ── PacketHandler ─────────────────────────────────────────────
        self.ph = PacketHandler(port, baudrate)
        self.ph.odo_reset()
        time.sleep(0.2)

        # ── ROS 인터페이스 ────────────────────────────────────────────
        qos = QoSProfile(depth=5)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT

        self.sub_cmd_vel = self.create_subscription(
            Twist, 'cmd_vel', self.cb_cmd_vel, 10)
        self.pub_joint   = self.create_publisher(JointState, 'joint_states', qos)
        self.pub_odom    = self.create_publisher(Odometry,   'odom',         10)
        self.tf_bc       = TransformBroadcaster(self)

        # 10ms(100Hz) 타이머
        self.timer = self.create_timer(0.01, self.update)

        # ── 상태 변수 ─────────────────────────────────────────────────
        self.enc_l_prev: int = None
        self.enc_r_prev: int = None
        self.x         = 0.0
        self.y         = 0.0
        self.theta     = 0.0
        self.lin_vel   = 0.0
        self.ang_vel   = 0.0
        self.time_prev = self.get_clock().now()
        self.whl_l_pos = 0.0
        self.whl_r_pos = 0.0

        self.print('RobotControl started (polling mode).')

    # ──────────────────────────────────────────────────────────────────
    def print(self, msg):
        self.get_logger().info(msg)

    def cb_cmd_vel(self, msg: Twist):
        v = max(-self.max_lin_vel, min(self.max_lin_vel, msg.linear.x))
        w = max(-self.max_ang_vel, min(self.max_ang_vel, msg.angular.z))
        # m/s → mm/s, rad/s → mrad/s
        self.ph.vw_command(v * 1000.0, w * 1000.0)

    # ──────────────────────────────────────────────────────────────────
    def update(self):
        # 1. 쿼리 송신
        self.ph.query_encod()

        # 2. 수신 파싱
        self.ph.read_packet()

        # 첫 수신 전 스킵
        if not self.ph._enc_received:
            return

        enc_l = self.ph._enc[0]
        enc_r = self.ph._enc[1]

        # 3. 첫 수신 시 이전값 초기화
        if self.enc_l_prev is None:
            self.enc_l_prev = enc_l
            self.enc_r_prev = enc_r
            self.time_prev  = self.get_clock().now()
            return

        # 4. 시간 간격
        time_now = self.get_clock().now()
        dt = (time_now - self.time_prev).nanoseconds * 1e-9
        self.time_prev = time_now
        if dt <= 0.0:
            return

        # 5. 엔코더 증분
        d_enc_l = enc_l - self.enc_l_prev
        d_enc_r = enc_r - self.enc_r_prev
        self.enc_l_prev = enc_l
        self.enc_r_prev = enc_r

        # 6. 점프 필터
        #    오버플로(32bit → 부호 전환) 또는 노이즈로 인한 급격한 점프만 차단
        #    정상 주행 범위를 충분히 허용하기 위해 max_enc_delta 사용
        if abs(d_enc_l) > self.max_enc_delta or abs(d_enc_r) > self.max_enc_delta:
            self.print(
                f'Encoder jump filtered: dL={d_enc_l}, dR={d_enc_r} '
                f'(max={self.max_enc_delta})'
            )
            # 이전값을 현재값으로 갱신해서 다음 프레임에서 정상 계산되도록 함
            return

        # 7. 오도메트리 계산
        dist_l = d_enc_l * self.dist_per_pulse
        dist_r = d_enc_r * self.dist_per_pulse

        delta_s     = (dist_l + dist_r) / 2.0
        delta_theta = (dist_r - dist_l) / self.wheel_sep

        mid_theta   = self.theta + delta_theta / 2.0
        self.x     += delta_s * math.cos(mid_theta)
        self.y     += delta_s * math.sin(mid_theta)
        self.theta += delta_theta
        self.theta  = (self.theta + math.pi) % (2.0 * math.pi) - math.pi

        self.lin_vel = delta_s     / dt
        self.ang_vel = delta_theta / dt

        # 8. 발행
        self._publish_odom(time_now)
        self._publish_tf(time_now)
        self._publish_joint(time_now, d_enc_l, d_enc_r)

    # ──────────────────────────────────────────────────────────────────
    def _publish_odom(self, stamp):
        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)

        odom = Odometry()
        odom.header.stamp    = stamp.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id  = 'base_footprint'

        odom.pose.pose.position.x    = self.x
        odom.pose.pose.position.y    = self.y
        odom.pose.pose.position.z    = 0.0
        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.pose.covariance = [
            0.05, 0.0,  0.0,  0.0,  0.0,  0.0,
            0.0,  0.05, 0.0,  0.0,  0.0,  0.0,
            0.0,  0.0,  1e6,  0.0,  0.0,  0.0,
            0.0,  0.0,  0.0,  1e6,  0.0,  0.0,
            0.0,  0.0,  0.0,  0.0,  1e6,  0.0,
            0.0,  0.0,  0.0,  0.0,  0.0,  0.1,
        ]
        odom.twist.twist.linear.x  = self.lin_vel
        odom.twist.twist.linear.y  = 0.0
        odom.twist.twist.angular.z = self.ang_vel
        odom.twist.covariance = [
            0.1, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.1, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.2,
        ]
        self.pub_odom.publish(odom)

    def _publish_tf(self, stamp):
        tf = TransformStamped()
        tf.header.stamp    = stamp.to_msg()
        tf.header.frame_id = 'odom'
        tf.child_frame_id  = 'base_footprint'
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.translation.z = 0.0
        tf.transform.rotation.x    = 0.0
        tf.transform.rotation.y    = 0.0
        tf.transform.rotation.z    = math.sin(self.theta / 2.0)
        tf.transform.rotation.w    = math.cos(self.theta / 2.0)
        self.tf_bc.sendTransform(tf)

    def _publish_joint(self, stamp, d_enc_l: int, d_enc_r: int):
        self.whl_l_pos += d_enc_l * self.dist_per_pulse / self.wheel_rad
        self.whl_r_pos += d_enc_r * self.dist_per_pulse / self.wheel_rad

        whl_l_vel = (self.lin_vel - self.wheel_sep / 2.0 * self.ang_vel) / self.wheel_rad
        whl_r_vel = (self.lin_vel + self.wheel_sep / 2.0 * self.ang_vel) / self.wheel_rad

        js = JointState()
        js.header.stamp    = stamp.to_msg()
        js.header.frame_id = 'base_link'
        js.name     = ['wheel_left_joint', 'wheel_right_joint']
        js.position = [self.whl_l_pos, self.whl_r_pos]
        js.velocity = [whl_l_vel, whl_r_vel]
        js.effort   = []
        self.pub_joint.publish(js)


# ──────────────────────────────────────────────────────────────────────
def main(args=None):
    rclpy.init(args=args)
    node = RobotControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.ph.close_port()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()