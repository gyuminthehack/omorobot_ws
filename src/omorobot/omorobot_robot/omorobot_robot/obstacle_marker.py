#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros
import math

CAMERA_OFFSET_M = 0.35  # 로봇 중심에서 후방 카메라까지의 거리 (35cm)

class ObstacleMarkerNode(Node):
    def __init__(self):
        super().__init__('obstacle_marker_node')

        self.sub = self.create_subscription(
            Point, '/obstacle_pos', self.obstacle_callback, 10)

        self.marker_pub = self.create_publisher(
            MarkerArray, '/obstacle_markers', 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.markers = {}
        self.marker_id = 0

        self.min_distance = 0.05
        self.max_markers = 50

        self.get_logger().info("✅ ObstacleMarkerNode 시작")

    def obstacle_callback(self, msg):
        try:
            tf = self.tf_buffer.lookup_transform(
                'map',
                'base_link',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1)
            )
        except Exception as e:
            self.get_logger().warn(f"TF 변환 실패: {e}")
            return

        robot_x = tf.transform.translation.x
        robot_y = tf.transform.translation.y
        q = tf.transform.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        # 후방 카메라 기준 yaw (로봇 전방 + 180도)
        rear_yaw = yaw + math.pi

        # 카메라 원점: 로봇 중심에서 후방 35cm 지점 (map 좌표)
        cam_x = robot_x + CAMERA_OFFSET_M * math.cos(rear_yaw)
        cam_y = robot_y + CAMERA_OFFSET_M * math.sin(rear_yaw)

        # msg.x, msg.y를 카메라 로컬 프레임 기준 오프셋으로 해석
        # msg.x = 카메라 전방(= 로봇 후방) 거리, msg.y = 좌우 거리
        local_x =  msg.x
        local_y = -msg.y  # 오른쪽 +y → map 기준 반전

        # 카메라 원점 기준으로 map 좌표 변환
        map_x = cam_x + local_x * math.cos(rear_yaw) - local_y * math.sin(rear_yaw)
        map_y = cam_y + local_x * math.sin(rear_yaw) + local_y * math.cos(rear_yaw)

        # 중복 마커 방지
        for existing in self.markers.values():
            ex = existing.pose.position.x
            ey = existing.pose.position.y
            dist = math.sqrt((map_x - ex) ** 2 + (map_y - ey) ** 2)
            if dist < self.min_distance:
                return

        # 최대 개수 초과 시 가장 오래된 마커 삭제
        if len(self.markers) >= self.max_markers:
            oldest_id = min(self.markers.keys())
            del self.markers[oldest_id]

        self.add_marker(map_x, map_y)

    def add_marker(self, x, y):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "obstacles"
        marker.id = self.marker_id
        marker.type = Marker.CYLINDER
        marker.action = Marker.ADD

        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = 0.1
        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.05
        marker.scale.y = 0.05
        marker.scale.z = 0.05

        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 0.5
        marker.color.a = 0.9

        marker.lifetime.sec = 0

        self.markers[self.marker_id] = marker
        self.marker_id += 1

        ma = MarkerArray()
        ma.markers = list(self.markers.values())
        self.marker_pub.publish(ma)

        self.get_logger().info(
            f"📍 마커 추가 #{self.marker_id-1} → map({x:.2f}, {y:.2f})")

    def clear_all_markers(self):
        ma = MarkerArray()
        for mid in self.markers:
            m = Marker()
            m.ns = "obstacles"
            m.id = mid
            m.action = Marker.DELETE
            ma.markers.append(m)
        self.marker_pub.publish(ma)
        self.markers.clear()
        self.marker_id = 0


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleMarkerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()