import json
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from gpiozero import OutputDevice

PIN_LED_R = 17
PIN_LED_Y = 27
PIN_LED_G = 22
PIN_LED_B = 23
PIN_BUZZER = 24

class LedController(Node):
    def __init__(self):
        super().__init__('led_controller')

        # GPIO (active_high=False 유지)
        self.led_r = OutputDevice(PIN_LED_R, active_high=False, initial_value=False)
        self.led_y = OutputDevice(PIN_LED_Y, active_high=False, initial_value=False)
        self.led_g = OutputDevice(PIN_LED_G, active_high=False, initial_value=False)
        self.led_b = OutputDevice(PIN_LED_B, active_high=False, initial_value=False)
        self.buzzer = OutputDevice(PIN_BUZZER, active_high=False, initial_value=False)

        # 상태
        self.is_moving = False
        self.last_cmd_time = self.get_clock().now()

        # ROS
        self.create_subscription(Twist, "/cmd_vel", self.cb_cmd_vel, 10)
        self.create_subscription(String, "/tower_command", self.cb_tower, 10)

        self.timer = self.create_timer(0.1, self.check_timeout)

        self.get_logger().info("🚀 LED Controller (RYGB) 시작")

    # ---------------- 색 제어 ----------------
    def set_color(self, r=False, y=False, g=False, b=False):
        self.led_r.value = r
        self.led_y.value = y
        self.led_g.value = g
        self.led_b.value = b

    def set_color_name(self, name):
        self.set_color(False, False, False, False)

        if name == "red":
            self.set_color(r=True)
        elif name == "yellow":
            self.set_color(y=True)
        elif name == "green":
            self.set_color(g=True)
        elif name == "blue":
            self.set_color(b=True)

    # ---------------- UI 명령 ----------------
    def cb_tower(self, msg: String):
        try:
            data = json.loads(msg.data)
        except:
            self.get_logger().warn("tower_command 파싱 실패")
            return

        color = data.get("color", "off")

        self.get_logger().info(f"UI 명령: {color}")

        if color == "off":
            self.set_color(False, False, False, False)
            self.buzzer.off()
            return

        self.set_color_name(color)

        if color == "red":
            self.buzzer.on()
        else:
            self.buzzer.off()

    # ---------------- 이동 감지 ----------------
    def cb_cmd_vel(self, msg: Twist):
        # 메시지가 올 때마다 시간 업데이트
        self.last_cmd_time = self.get_clock().now()
        
        now_moving = abs(msg.linear.x) > 0.001 or abs(msg.angular.z) > 0.001

        if now_moving != self.is_moving:
            self.is_moving = now_moving

            if self.is_moving:
                self.set_color_name("blue")
                self.buzzer.on()
                self.get_logger().info("🔵 로봇 이동 시작 -> LED/부저 ON")
            else:
                self.set_color(False, False, False, False)
                self.buzzer.off()
                self.get_logger().info("⚫ 로봇 정지 -> LED/부저 OFF")

    def check_timeout(self):
        elapsed = (self.get_clock().now() - self.last_cmd_time).nanoseconds * 1e-9
        
        if elapsed > 0.5 and self.is_moving:
            self.get_logger().warn("cmd_vel 타임아웃! 안전을 위해 정지 상태로 전환")
            self.is_moving = False
            self.set_color(False, False, False, False)
            self.buzzer.off()

    def destroy_node(self):
        self.set_color(False, False, False, False)
        self.buzzer.off()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LedController()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

# import json
# import rclpy
# from rclpy.node import Node
# from geometry_msgs.msg import Twist
# from std_msgs.msg import String
# from gpiozero import OutputDevice

# # GPIO 핀
# PIN_LED_R = 17
# PIN_LED_G = 27
# PIN_LED_B = 23
# PIN_BUZZER = 24


# class LedController(Node):
#     def __init__(self):
#         super().__init__('led_controller')

#         # GPIO
#         self.led_r = OutputDevice(PIN_LED_R, active_high=False, initial_value=False)
#         self.led_g = OutputDevice(PIN_LED_G, active_high=False, initial_value=False)
#         self.led_b = OutputDevice(PIN_LED_B, active_high=False, initial_value=False)
#         self.buzzer = OutputDevice(PIN_BUZZER, active_high=False, initial_value=False)

#         # 상태
#         self.is_moving = False
#         self.last_cmd_time = self.get_clock().now()

#         # ROS
#         self.create_subscription(Twist, "/cmd_vel", self.cb_cmd_vel, 10)
#         self.create_subscription(String, "/tower_command", self.cb_tower, 10)

#         self.timer = self.create_timer(0.1, self.check_timeout)

#         self.get_logger().info("LED Controller + Tower Control 시작")

#     # ---------------- 색 제어 ----------------
#     def set_color(self, r=False, g=False, b=False):
#         self.led_r.value = r
#         self.led_g.value = g
#         self.led_b.value = b

#     def set_color_name(self, name):
#         self.set_color(False, False, False)

#         if name == "red":
#             self.set_color(r=True)
#         elif name == "green":
#             self.set_color(g=True)
#         elif name == "blue":
#             self.set_color(b=True)
#         elif name == "yellow":
#             self.set_color(r=True, g=True)
#         elif name == "orange":
#             self.set_color(r=True, g=True)

#     # ---------------- UI 명령 ----------------
#     def cb_tower(self, msg: String):
#         try:
#             data = json.loads(msg.data)
#         except:
#             self.get_logger().warn("tower_command 파싱 실패")
#             return

#         color = data.get("color", "off")

#         self.get_logger().info(f"UI 명령: {color}")

#         if color == "off":
#             self.set_color(False, False, False)
#             self.buzzer.off()
#             return

#         self.set_color_name(color)

#         if color == "red":
#             self.buzzer.on()
#         else:
#             self.buzzer.off()

#     # ---------------- 이동 감지 ----------------
#     def cb_cmd_vel(self, msg: Twist):
#         # 메시지가 올 때마다 마지막 수신 시간 업데이트 (타임아웃 체크용)
#         self.last_cmd_time = self.get_clock().now()
        
#         # 현재 메시지 기준 이동 여부 판단
#         now_moving = abs(msg.linear.x) > 0.001 or abs(msg.angular.z) > 0.001

#         # [수정] 상태가 '변화'할 때만 GPIO 제어 (깜빡임 방지 핵심)
#         if now_moving != self.is_moving:
#             self.is_moving = now_moving

#             if self.is_moving:
#                 self.set_color_name("blue")
#                 self.buzzer.on()
#                 self.get_logger().info("🔵 로봇 이동 시작 -> LED/부저 ON")
#             else:
#                 self.set_color(False, False, False)
#                 self.buzzer.off()
#                 self.get_logger().info("⚫ 로봇 정지 -> LED/부저 OFF")

#     def check_timeout(self):
#         # 마지막 cmd_vel 수신 후 0.5초 지나면 정지로 간주
#         elapsed = (self.get_clock().now() - self.last_cmd_time).nanoseconds * 1e-9
        
#         if elapsed > 0.5 and self.is_moving:
#             self.get_logger().warn("cmd_vel 타임아웃! 안전을 위해 정지 상태로 전환")
#             self.is_moving = False
#             self.set_color(False, False, False)
#             self.buzzer.off()

#     def destroy_node(self):
#         self.set_color(False, False, False)
#         self.buzzer.off()
#         super().destroy_node()


# def main(args=None):
#     rclpy.init(args=args)
#     node = LedController()
#     try:
#         rclpy.spin(node)
#     finally:
#         node.destroy_node()
#         rclpy.shutdown()


# if __name__ == '__main__':
#     main()