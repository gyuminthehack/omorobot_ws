# import serial
# import time
# import rclpy
# from rclpy.node import Node

# class OdomTestNode(Node):
#     def __init__(self):
#         super().__init__('odom_test_node')
#         self.declare_parameter('port', '/dev/ttyMCU')
#         self.declare_parameter('baudrate', 115200)
        
#         self.port = self.get_parameter('port').value
#         self.baudrate = self.get_parameter('baudrate').value
        
#         try:
#             self.ser = serial.Serial(self.port, self.baudrate, timeout=1)
#             self.get_logger().info(f"Opened serial port: {self.port}")
#         except Exception as e:
#             self.get_logger().error(f"Could not open port: {e}")
#             raise e

#     def send_command(self, cmd):
#         """Standard R1V2 terminator: \r"""
#         command = cmd + "\r"
#         self.ser.write(command.encode())
#         time.sleep(0.2) # Essential delay for MCU processing

#     def init_mcu(self):
#         """Comprehensive R1V2 Initialization Sequence"""
#         self.get_logger().info("Starting Deep Initialization...")
        
#         # 1. Stop all previous streams
#         self.send_command("$SPEEN,0")
#         self.send_command("$SCBEN,0")
        
#         # 2. Reset internal state
#         self.send_command("$SODO") # Reset Odometry
        
#         # 3. Assign Registers (Verify exactly what to send)
#         # Register 0 to 2 are standard for OmoRobot R1V2
#         self.send_command("$SREGI,0,QENCOD")
#         self.send_command("$SREGI,1,QODO")
#         self.send_command("$SREGI,2,QDIFFV")
        
#         # 4. Set Transmission Parameters
#         self.send_command("$SPERI,20") # 20ms period (50Hz)
        
#         # 5. Enable Streams (Try both standard and callback)
#         self.send_command("$SPEEN,1")
#         self.send_command("$SCBEN,1") 
        
#         self.get_logger().info("All commands accepted. Waiting for stream...")
#         self.send_command("?")

#     def run(self):
#         self.init_mcu()
        
#         print("\n" + "="*60)
#         print("  OMOROBOT R1V2 ODOMETRY MONITOR (ROS 2 VER.)")
#         print("="*60)
#         print(" [RAW RECEIVE] : Blue | [ENCODER] : Green | [ODOM] : Cyan")
#         print("-" * 60)
        
#         try:
#             while rclpy.ok():
#                 if self.ser.in_waiting > 0:
#                     raw_data = self.ser.readline()
#                     if not raw_data: continue

#                     # 1. Print Raw Data (Blue)
#                     print(f"\033[94m[RAW]\033[0m {raw_data.strip()}")

#                     # 2. Decode and Find Header
#                     try:
#                         line = raw_data.decode('utf-8', 'ignore').strip()
#                         # Support both # and $ headers
#                         header_pos = max(line.find('#'), line.find('$'))
#                         if header_pos == -1: continue
                        
#                         content = line[header_pos+1:]
#                         parts = content.split(',')
#                         header = parts[0]

#                         # 3. Parse based on Original Headers
#                         if header.startswith('QENCOD') and len(parts) >= 3:
#                             print(f"\033[92m[ENCODER]\033[0m L: {parts[1]:>8} | R: {parts[2]:>8}")
                        
#                         elif header.startswith('QODO') and len(parts) >= 3:
#                             print(f"\033[96m[ODOM   ]\033[0m X: {parts[1]:>8} | Y: {parts[2]:>8}")

#                     except Exception as e:
#                         pass # Ignore parsing noise
                
#                 time.sleep(0.005)
                
#         except KeyboardInterrupt:
#             self.send_command("$SPEEN,0") # Stop MCU on exit
#             print("\nMonitoring stopped.")
#         finally:
#             self.ser.close()

# def main(args=None):
#     rclpy.init(args=args)
#     try:
#         node = OdomTestNode()
#         node.run()
#     except Exception:
#         pass
#     finally:
#         rclpy.shutdown()

# if __name__ == '__main__':
#     main()

import rclpy
from rclpy.node import Node
import serial
import time

class OdomLoopbackTest(Node):
    def __init__(self):
        super().__init__('odom_test_node')
        # Declare parameters for easy port changes
        self.declare_parameter('port', '/dev/ttyMCU')
        self.declare_parameter('baudrate', 115200)
        
        self.port = self.get_parameter('port').value
        self.baudrate = self.get_parameter('baudrate').value
        
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=1.0)
            self.get_logger().info(f"--- RS-232 Hardware Loopback Test ---")
            self.get_logger().info(f"Target Port: {self.port} | Baudrate: {self.baudrate}")
        except Exception as e:
            self.get_logger().error(f"Failed to open port {self.port}: {e}")
            self.get_logger().error("Hint: Check if the device is connected or run 'sudo chmod 666 /dev/ttyMCU'")
            raise e

        # Timer to run the test every 1 second
        self.timer = self.create_timer(1.0, self.timer_callback)
        self.test_payload = "ODOM_SERIAL_CHECK"
        self.get_logger().info("Please ensure TX and RX pins are jumpered (shorted).")

    def timer_callback(self):
        # R1V2 표준 초기화 명령 시퀀스 (하나씩 테스트)
        # 1. 일단 현재 스트리밍을 멈추고 다시 시작해보기
        commands = [
            "$SCBEN,0",      # Callback Disable
            "$SPEEN,0",      # Periodic Disable
            "$SREGI,0,ENC",  # Register 0: Encoder (QENCOD 대신 ENC 시도)
            "$SREGI,1,ODO",  # Register 1: Odometry (QODO 대신 ODO 시도)
            "$SPERI,20",     # 20ms 간격
            "$SPEEN,1",      # Periodic Enable
            "$SCBEN,1"       # Callback Enable
        ]
        
        # 이번에는 루프백 테스트가 아니라 진짜 명령어를 하나씩 날려봅니다.
        for cmd in commands:
            self.ser.write((cmd + "\r").encode()) # \r\n 대신 \r 만 사용
            time.sleep(0.05)
            
        self.get_logger().info("Sent initialization commands to MCU...")

        # 수신 데이터 확인
        if self.ser.in_waiting > 0:
            raw_rx = self.ser.readline()
            rx_data = raw_rx.decode('utf-8', 'ignore').strip()
            # [RAW] 메시지로 뭐가 오는지 실시간 확인
            self.get_logger().info(f"\033[94m[RAW RECEIVE]\033[0m {rx_data}")

    def __del__(self):
        if hasattr(self, 'ser') and self.ser.is_open:
            self.ser.close()

def main(args=None):
    rclpy.init(args=args)
    try:
        node = OdomLoopbackTest()
        rclpy.spin(node)
    except Exception:
        pass
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()