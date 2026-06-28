import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import String
from geometry_msgs.msg import Twist, PoseStamped
from nav2_msgs.action import NavigateToPose
# [추가] Nav2 노드들의 베이스 프레임을 동적으로 바꾸기 위한 서비스 인터페이스
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue

# ── 모드 상수 ─────────────────────────────────────────────────────────
MODE_MANUAL    = 'manual'
MODE_FOLLOWING = 'following'
MODE_PATROL    = 'patrol'


class ModeManager(Node):
    def __init__(self):
        super().__init__('mode_manager')

        # ── 파라미터 ──────────────────────────────────────────────────
        self.declare_parameter('default_mode',       MODE_MANUAL)
        self.declare_parameter('patrol_loop',        True)   # 순찰 반복 여부
        self.declare_parameter('goal_timeout',       30.0)   # 목표 도달 타임아웃 [s]

        self.patrol_loop  = self.get_parameter('patrol_loop').value
        self.goal_timeout = self.get_parameter('goal_timeout').value

        # ── 상태 변수 ─────────────────────────────────────────────────
        self.current_mode     = self.get_parameter('default_mode').value
        self.patrol_index     = 0
        self._goal_handle     = None
        self._sending_goal    = False
        self._last_goal_time  = None

        # [수정] UI에서 주지 않아도 에러가 나지 않도록 카카오 데이터센터 정적 고정 좌표를 디폴트로 탑재
        self.waypoints = [
            {'x': 0.0143, 'y': -0.5468, 'yaw': 0.0},
            {'x': 3.8416, 'y': -0.4278, 'yaw': 0.0},
            {'x': -0.1524, 'y': -5.6461, 'yaw': 0.0}
        ]

        self.current_active_frame = 'base_link'

        # ── ROS 인터페이스 ────────────────────────────────────────────
        # 구독
        self.sub_mode     = self.create_subscription(String, '/mode_command',  self.cb_mode,        10)
        self.sub_teleop   = self.create_subscription(Twist,  '/teleop_cmd',    self.cb_teleop,      10)
        self.sub_follower = self.create_subscription(Twist,  '/follower_cmd',  self.cb_follower,    10)
        self.sub_waypoint = self.create_subscription(String, '/waypoints',     self.cb_waypoints,   10)

        # 발행
        self.pub_cmd      = self.create_publisher(Twist,  '/cmd_vel',         10)
        self.pub_status   = self.create_publisher(String, '/robot_status',    10)

        # [추가] 프레임 변경 대상 Nav2 핵심 노드 파라미터 클라이언트 구성
        self.nav2_nodes = [
            '/controller_server',
            '/local_costmap/local_costmap',
            '/global_costmap/global_costmap'
        ]
        self.param_clients = {}
        for node_name in self.nav2_nodes:
            srv_name = f'{node_name}/set_parameters'
            self.param_clients[node_name] = self.create_client(SetParameters, srv_name)

        # nav2 액션 클라이언트
        self._nav_client  = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # 순찰 모드 타이머 (1Hz — goal 전송 및 타임아웃 감지)
        self.patrol_timer = self.create_timer(1.0, self.patrol_tick)

        self.get_logger().info(f'ModeManager started | 초기 모드: {self.current_mode} (기본 웨이포인트 {len(self.waypoints)}개 로드됨)')
        self._publish_status()

    # ──────────────────────────────────────────────────────────────────
    # 모드 전환
    # ──────────────────────────────────────────────────────────────────
    def cb_mode(self, msg: String):
        cmd = msg.data.strip().lower()

        if cmd == 'patrol_stop':
            self._cancel_goal()
            self.current_mode = MODE_MANUAL
            self.change_nav2_frame('base_link') # [추가] 축 정방향 원복
            self.stop_robot()
            self.get_logger().info('순찰 중지 → 수동 모드 전환 및 프레임 원복')
            self._publish_status()
            return

        if cmd not in [MODE_MANUAL, MODE_FOLLOWING, MODE_PATROL]:
            self.get_logger().warn(f'알 수 없는 모드: {cmd}')
            return

        if cmd == self.current_mode:
            return

        # 이전 모드 정리
        self._cancel_goal()
        self.stop_robot()

        self.current_mode = cmd
        self.get_logger().info(f'모드 전환 → {cmd}')

        if cmd == MODE_PATROL:
            if not self.waypoints:
                self.get_logger().warn('waypoint가 없습니다. 먼저 waypoint를 설정하세요.')
                self.current_mode = MODE_MANUAL
            else:
                # [추가] 순찰 모드 진입 시 Nav2 프레임을 역방향(base_link_patrol)으로 전환
                self.change_nav2_frame('base_link_patrol')
                self.patrol_index = 0
                self._send_next_waypoint()
        else:
            # [추가] 순찰 모드 외의 다른 모드(manual, following)로 가면 다시 원래 축(base_link)으로 복구
            self.change_nav2_frame('base_link')

        self._publish_status()

    # [추가] Nav2 노드들의 robot_base_frame을 바꾸는 가벼운 핵심 유틸 함수
    def change_nav2_frame(self, target_frame):
        if self.current_active_frame == target_frame:
            return
        for node_name, client in self.param_clients.items():
            if not client.service_is_ready():
                continue
            req = SetParameters.Request()
            param = Parameter(
                name='robot_base_frame',
                value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=target_frame)
            )
            req.parameters.append(param)
            client.call_async(req)
        self.current_active_frame = target_frame
        self.get_logger().info(f'🔄 Nav2 베이스 프레임 스위칭 완료 -> [{target_frame}]')

    # ──────────────────────────────────────────────────────────────────
    # cmd_vel 중계
    # ──────────────────────────────────────────────────────────────────
    def cb_teleop(self, msg: Twist):
        """수동 모드일 때만 teleop 입력을 cmd_vel로 중계"""
        if self.current_mode == MODE_MANUAL:
            self.pub_cmd.publish(msg)

    def cb_follower(self, msg: Twist):
        """팔로잉 모드일 때만 follower 출력을 cmd_vel로 중계"""
        if self.current_mode == MODE_FOLLOWING:
            self.pub_cmd.publish(msg)

    # ──────────────────────────────────────────────────────────────────
    # waypoint 수신
    # ──────────────────────────────────────────────────────────────────
    def cb_waypoints(self, msg: String):
        """
        JSON 형식으로 waypoint 수신 (UI에서 수동으로 새 패스를 줄 경우 갱신 가능)
        '[{"x": 1.0, "y": 2.0, "yaw": 0.0}, ...]'
        """
        import json
        try:
            data = json.loads(msg.data)
            self.waypoints = data
            self.get_logger().info(f'waypoint {len(data)}개 새로 수신하여 동적 갱신: {data}')
        except Exception as e:
            self.get_logger().error(f'waypoint 파싱 실패: {e}')

    # ──────────────────────────────────────────────────────────────────
    # 순찰 모드
    # ──────────────────────────────────────────────────────────────────
    def patrol_tick(self):
        """순찰 모드 상태 관리 (1Hz)"""
        if self.current_mode != MODE_PATROL:
            return
        if self._sending_goal:
            # 타임아웃 확인
            if self._last_goal_time is not None:
                elapsed = (self.get_clock().now() - self._last_goal_time).nanoseconds * 1e-9
                if elapsed > self.goal_timeout:
                    self.get_logger().warn(f'목표 타임아웃 → 다음 waypoint로')
                    self._sending_goal = False
                    self._next_patrol_index()
                    self._send_next_waypoint()

    def _send_next_waypoint(self):
        if not self.waypoints or self.current_mode != MODE_PATROL:
            return
        if self._sending_goal:
            return
        if not self._nav_client.wait_for_server(timeout_sec=0.0):
            self.get_logger().warn('nav2 서버 연결 대기 중...')
            return

        wp = self.waypoints[self.patrol_index]
        goal_pose = PoseStamped()
        goal_pose.header.frame_id = 'map'
        goal_pose.header.stamp    = self.get_clock().now().to_msg()
        goal_pose.pose.position.x = float(wp['x'])
        goal_pose.pose.position.y = float(wp['y'])
        goal_pose.pose.position.z = 0.0

        yaw = float(wp.get('yaw', 0.0))
        goal_pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal_pose.pose.orientation.w = math.cos(yaw / 2.0)

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose          = goal_pose
        goal_msg.behavior_tree = ''

        self._sending_goal   = True
        self._last_goal_time = self.get_clock().now()

        future = self._nav_client.send_goal_async(goal_msg)
        future.add_done_callback(self._goal_response_cb)

        self.get_logger().info(
            f'순찰 [{self.patrol_index + 1}/{len(self.waypoints)}] → '
            f'x={wp["x"]:.2f}, y={wp["y"]:.2f}, yaw={yaw:.2f}'
        )
        self._publish_status()

    def _goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Goal rejected')
            self._sending_goal = False
            return

        self._goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._goal_result_cb)

    def _goal_result_cb(self, future):
        self._sending_goal = False
        self._goal_handle  = None

        if self.current_mode != MODE_PATROL:
            return

        self.get_logger().info(
            f'waypoint [{self.patrol_index + 1}] 도달 완료'
        )
        self._next_patrol_index()

        # 순찰 완료 시 반복 여부 확인
        if self.patrol_index == 0 and not self.patrol_loop:
            self.get_logger().info('순찰 완료 → 수동 모드 전환')
            self.current_mode = MODE_MANUAL
            self.change_nav2_frame('base_link') # 축 복구
            self._publish_status()
            return

        self._send_next_waypoint()

    def _next_patrol_index(self):
        self.patrol_index = (self.patrol_index + 1) % len(self.waypoints)

    # ──────────────────────────────────────────────────────────────────
    # 유틸
    # ──────────────────────────────────────────────────────────────────
    def stop_robot(self):
        self.pub_cmd.publish(Twist())

    def _cancel_goal(self):
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
            self._goal_handle  = None
        self._sending_goal = False

    def _publish_status(self):
        """현재 상태를 웹 UI로 전송"""
        import json
        status = {
            'mode':          self.current_mode,
            'patrol_index':  self.patrol_index,
            'waypoint_count': len(self.waypoints),
        }
        msg = String()
        msg.data = json.dumps(status)
        self.pub_status.publish(msg)


# ──────────────────────────────────────────────────────────────────────
def main(args=None):
    rclpy.init(args=args)
    node = ModeManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node._cancel_goal()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()