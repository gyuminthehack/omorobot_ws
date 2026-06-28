import os
import sys
import rclpy
import select
from rclpy.node import Node
from rclpy.qos import QoSProfile
from geometry_msgs.msg import Twist

ROBOT_MODEL = os.getenv('ROBOT_MODEL', 'R2MINI')

if os.name == 'nt':
    import msvcrt
else:
    import tty
    import termios

if ROBOT_MODEL == 'R2MINI':
    MAX_LIN_VEL  = 1.2
    MAX_ANG_VEL  = 0.8
    STEP_LIN_VEL = 0.1
    STEP_ANG_VEL = 0.1
else:
    MAX_LIN_VEL  = 1.2
    MAX_ANG_VEL  = 0.8
    STEP_LIN_VEL = 0.1
    STEP_ANG_VEL = 0.1

msg = f'''
Control your mobile robot~~
----------------------------------------------------------------------
Moving around:
        w
    a   s   d
        x
w/x: increase/decrease linear velocity (0 ~ {MAX_LIN_VEL}m/s)
a/d: increase/decrease angular velocity (0 ~ {MAX_ANG_VEL}rad/s)
space, s: force stop
----------------------------------------------------------------------
CTRL+C to quit
'''


class TeleopKeyboard(Node):
    def __init__(self):
        super().__init__('teleop_keyboard')
        qos_profile = QoSProfile(depth=10)
        self.publisher = self.create_publisher(Twist, 'cmd_vel', qos_profile)
        if os.name != 'nt':
            self.settings = termios.tcgetattr(sys.stdin)
        else:
            self.settings = None

    def publish(self, msg):
        self.publisher.publish(msg)

    def print(self, str_info):
        self.get_logger().info(str_info)

    def constrain(self, vel, min_vel, max_vel):
        return min(max_vel, max(min_vel, vel))

    def keyin(self):
        if os.name == 'nt':
            return msvcrt.getch().decode('utf-8')
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key


def main(args=None):
    rclpy.init(args=args)
    node = TeleopKeyboard()
    keyin_cnt = 0
    target_lin_vel = 0.0
    target_ang_vel = 0.0
    twist = Twist()

    try:
        print(msg)
        while True:
            key = node.keyin()

            if key == 'w' or key.lower() == 'w':
                target_lin_vel = node.constrain(
                    target_lin_vel + STEP_LIN_VEL, -MAX_LIN_VEL, MAX_LIN_VEL)
                keyin_cnt += 1
                node.print(f'linear {target_lin_vel:.2f},\t angular {target_ang_vel:.2f}')

            elif key == 'x' or key.lower() == 'x':
                target_lin_vel = node.constrain(
                    target_lin_vel - STEP_LIN_VEL, -MAX_LIN_VEL, MAX_LIN_VEL)
                keyin_cnt += 1
                node.print(f'linear {target_lin_vel:.2f},\t angular {target_ang_vel:.2f}')

            elif key == 'a' or key.lower() == 'a':
                target_ang_vel = node.constrain(
                    target_ang_vel + STEP_ANG_VEL, -MAX_ANG_VEL, MAX_ANG_VEL)
                keyin_cnt += 1
                node.print(f'linear {target_lin_vel:.2f},\t angular {target_ang_vel:.2f}')

            elif key == 'd' or key.lower() == 'd':
                target_ang_vel = node.constrain(
                    target_ang_vel - STEP_ANG_VEL, -MAX_ANG_VEL, MAX_ANG_VEL)
                keyin_cnt += 1
                node.print(f'linear {target_lin_vel:.2f},\t angular {target_ang_vel:.2f}')

            elif key == ' ' or key == 's' or key.lower() == 's':
                target_lin_vel = 0.0
                target_ang_vel = 0.0
                keyin_cnt += 1
                node.print(f'STOP')

            else:
                if key == '\x03':
                    break

            if keyin_cnt == 20:
                print(msg)
                keyin_cnt = 0

            # ── 즉각 반응: smooth_accel_decel 제거, target 값 바로 적용 ──
            twist.linear.x  = target_lin_vel
            twist.linear.y  = 0.0
            twist.linear.z  = 0.0
            twist.angular.x = 0.0
            twist.angular.y = 0.0
            twist.angular.z = target_ang_vel
            node.publish(twist)

    except Exception as e:
        print(e)

    finally:
        twist.linear.x  = 0.0
        twist.linear.y  = 0.0
        twist.linear.z  = 0.0
        twist.angular.x = 0.0
        twist.angular.y = 0.0
        twist.angular.z = 0.0
        node.publish(twist)
        if os.name != 'nt':
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, node.settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()