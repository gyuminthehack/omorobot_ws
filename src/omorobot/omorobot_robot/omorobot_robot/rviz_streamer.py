"""
rviz_streamer.py — ROS2 노드 버전
RViz 화면을 캡처해서 Flask MJPEG로 스트리밍하는 ROS2 노드.

실행:
    ros2 run omorobot_robot rviz_streamer

접속:
    http://놋북IP:5000/stream
    http://놋북IP:5000/stream?topic=/rviz&type=mjpeg  (web_video_server 호환)
"""

import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from flask import Flask, Response, render_template_string
from mss import mss


class RvizStreamer(Node):

    def __init__(self):
        super().__init__('rviz_streamer')

        # ── 파라미터 ──────────────────────────────────────────────────
        self.declare_parameter('capture_fps',    15)
        self.declare_parameter('stream_width',   960)
        self.declare_parameter('stream_height',  540)
        self.declare_parameter('jpeg_quality',   75)
        self.declare_parameter('flask_port',     5000)
        self.declare_parameter('monitor_index',  1)   # 1=첫번째 모니터

        self.capture_fps   = self.get_parameter('capture_fps').value
        self.stream_width  = self.get_parameter('stream_width').value
        self.stream_height = self.get_parameter('stream_height').value
        self.jpeg_quality  = self.get_parameter('jpeg_quality').value
        self.flask_port    = self.get_parameter('flask_port').value
        self.monitor_index = self.get_parameter('monitor_index').value

        # ── 프레임 버퍼 ───────────────────────────────────────────────
        self.frame_lock   = threading.Lock()
        self.latest_frame = None

        # ── 캡처 스레드 시작 ──────────────────────────────────────────
        self.capture_thread = threading.Thread(
            target=self._capture_loop, daemon=True
        )
        self.capture_thread.start()

        # ── Flask 스레드 시작 ─────────────────────────────────────────
        self.flask_app = self._create_flask_app()
        self.flask_thread = threading.Thread(
            target=lambda: self.flask_app.run(
                host='0.0.0.0',
                port=self.flask_port,
                threaded=True,
                use_reloader=False   # ROS2 노드 안에서는 reloader 끄기
            ),
            daemon=True
        )
        self.flask_thread.start()

        self.get_logger().info(
            f'RvizStreamer started | '
            f'monitor={self.monitor_index}  '
            f'{self.stream_width}x{self.stream_height} @ {self.capture_fps}fps\n'
            f'스트림 주소: http://0.0.0.0:{self.flask_port}/stream'
        )

    # ──────────────────────────────────────────────────────────────────
    def _capture_loop(self):
        sct      = mss()
        monitor  = sct.monitors[self.monitor_index]
        interval = 1.0 / self.capture_fps

        while rclpy.ok():
            t0 = time.time()

            sct_img     = sct.grab(monitor)
            img         = np.array(sct_img)
            img_bgr     = cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
            img_resized = cv2.resize(
                img_bgr,
                (self.stream_width, self.stream_height),
                interpolation=cv2.INTER_LINEAR
            )

            ret, jpeg = cv2.imencode(
                '.jpg', img_resized,
                [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality]
            )
            if ret:
                with self.frame_lock:
                    self.latest_frame = jpeg.tobytes()

            elapsed = time.time() - t0
            sleep_t = interval - elapsed
            if sleep_t > 0:
                time.sleep(sleep_t)

    # ──────────────────────────────────────────────────────────────────
    def _generate(self):
        while True:
            with self.frame_lock:
                frame = self.latest_frame

            if frame is None:
                time.sleep(0.05)
                continue

            yield (
                b'--frame\r\n'
                b'Content-Type: image/jpeg\r\n\r\n'
                + frame +
                b'\r\n'
            )
            time.sleep(1.0 / self.capture_fps)

    # ──────────────────────────────────────────────────────────────────
    def _create_flask_app(self):
        app = Flask(__name__)
        streamer = self   # 클로저용 참조

        @app.route('/stream')
        def stream():
            """
            web_video_server URL 패턴 호환
            ?topic=, ?type= 파라미터는 무시하고 스트림 반환
            """
            return Response(
                streamer._generate(),
                mimetype='multipart/x-mixed-replace; boundary=frame'
            )

        @app.route('/')
        def index():
            return render_template_string('''
<!DOCTYPE html>
<html>
<head>
  <title>RViz Stream</title>
  <style>
    body { margin:0; background:#111; display:flex;
           align-items:center; justify-content:center; height:100vh; }
    img  { max-width:100%; max-height:100vh; }
  </style>
</head>
<body>
  <img src="/stream" alt="RViz Stream">
</body>
</html>
            ''')

        return app


# ──────────────────────────────────────────────────────────────────────
def main(args=None):
    rclpy.init(args=args)
    node = RvizStreamer()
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