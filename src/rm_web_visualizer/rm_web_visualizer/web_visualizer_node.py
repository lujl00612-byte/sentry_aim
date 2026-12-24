#!/usr/bin/env python3
"""Lightweight Web MJPEG video streamer and telemetry visualizer for RM auto-aim."""

from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import threading
import time
from urllib.parse import parse_qs, urlparse

from ament_index_python.packages import get_package_share_directory
from auto_aim_interfaces.msg import Anglesolver, RecieveData, SendData, TrackerTarget
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Float64


class ImageStreamBuffer:
    """Thread-safe latest-frame buffer for a single CompressedImage topic."""

    def __init__(self, topic: str):
        self.topic = topic
        self.condition = threading.Condition()
        self.frame_bytes: bytes = b''
        self.frame_seq: int = 0
        self.last_rx_time: float = 0.0
        self.viewer_count: int = 0
        self.subscription = None
        self._rx_timestamps = deque(maxlen=60)

    def update(self, data: bytes) -> None:
        now = time.monotonic()
        with self.condition:
            self.frame_bytes = data
            self.frame_seq += 1
            self.last_rx_time = now
            self._rx_timestamps.append(now)
            self.condition.notify_all()

    def stats(self) -> dict:
        now = time.monotonic()
        with self.condition:
            while self._rx_timestamps and now - self._rx_timestamps[0] > 2.0:
                self._rx_timestamps.popleft()
            if len(self._rx_timestamps) >= 2:
                span = self._rx_timestamps[-1] - self._rx_timestamps[0]
                fps = (len(self._rx_timestamps) - 1) / span if span > 1e-6 else 0.0
            else:
                fps = 0.0
            age = (now - self.last_rx_time) if self.last_rx_time > 0 else -1.0
            return {
                'topic': self.topic,
                'fps': round(fps, 1),
                'frame_kb': round(len(self.frame_bytes) / 1024.0, 1),
                'viewers': self.viewer_count,
                'online': 0.0 <= age < 2.0,
            }


class WebVisualizerNode(Node):
    """ROS 2 node serving MJPEG streams and SSE telemetry to web browsers."""

    def __init__(self):
        super().__init__('rm_web_visualizer')

        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('port', 8080)
        self.declare_parameter('default_image_topic', '/detector/result_img/compressed')
        self.declare_parameter(
            'image_topics',
            [
                '/detector/result_img/compressed',
                '/detector/binary_img/compressed',
                '/detector/initial_img/compressed',
                '/detector/number_img/compressed',
                '/detector/gray_img/compressed',
                '/detector/compressed_img',
            ],
        )
        self.declare_parameter('max_fps', 30.0)
        self.declare_parameter('status_rate', 15.0)
        self.declare_parameter('program_mode', 2)

        self.host = str(self.get_parameter('host').value)
        self.port = int(self.get_parameter('port').value)
        self.default_image_topic = str(self.get_parameter('default_image_topic').value)
        self.configured_topics = list(self.get_parameter('image_topics').value)
        self.max_fps = float(self.get_parameter('max_fps').value)
        self.status_rate = max(1.0, float(self.get_parameter('status_rate').value))
        self.program_mode = int(self.get_parameter('program_mode').value)

        self.index_html = self._load_index_html()

        # On-demand image stream buffers (subscriptions managed on ROS main thread)
        self._streams_lock = threading.Lock()
        self._streams: dict[str, ImageStreamBuffer] = {}
        self._discovered_image_topics: list[str] = list(self.configured_topics)

        # Telemetry state
        self._telemetry_lock = threading.Lock()
        self._telemetry = {
            'program_mode': self.program_mode,
            'tracker': {'online': False, 'ts': 0.0},
            'send': {'online': False, 'ts': 0.0},
            'recieve': {'online': False, 'ts': 0.0},
            'solver': {'online': False, 'ts': 0.0},
            'latency': {'online': False, 'ts': 0.0, 'ms': 0.0},
        }

        # Telemetry subscriptions (all BEST_EFFORT so they match both Reliable and SensorDataQoS)
        sensor_qos = qos_profile_sensor_data
        best_effort_10 = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.create_subscription(
            TrackerTarget, '/tracker/target', self._tracker_cb, sensor_qos
        )
        self.create_subscription(
            SendData, '/send_pack', self._send_cb, sensor_qos
        )
        self.create_subscription(
            RecieveData, '/recieve_pack', self._recieve_cb, sensor_qos
        )
        self.create_subscription(
            Anglesolver, '/angle_solver', self._solver_cb, sensor_qos
        )
        self.create_subscription(
            Float64, '/latency', self._latency_cb, best_effort_10
        )

        # Periodically sync on-demand image subscriptions in the ROS spin thread (20 Hz)
        self.create_timer(0.05, self._sync_image_subscriptions)
        # Periodically discover available CompressedImage topics (0.5 Hz)
        self.create_timer(2.0, self._discover_image_topics)

        # Start HTTP server in background daemon thread
        self._httpd = self._start_http_server()
        self.get_logger().info(
            f'Web visualizer listening on http://{self.host}:{self.port} '
            f'(default topic: {self.default_image_topic}, max_fps: {self.max_fps})'
        )

    def _load_index_html(self) -> bytes:
        candidates = [
            os.path.join(os.path.dirname(__file__), 'static', 'index.html'),
        ]
        try:
            share_dir = get_package_share_directory('rm_web_visualizer')
            candidates.append(os.path.join(share_dir, 'static', 'index.html'))
        except Exception:
            pass

        for path in candidates:
            if os.path.isfile(path):
                with open(path, 'rb') as f:
                    return f.read()
        self.get_logger().error('index.html not found!')
        return b'<html><body><h1>index.html not found</h1></body></html>'

    # ---- ROS telemetry callbacks ----

    def _tracker_cb(self, msg: TrackerTarget) -> None:
        now = time.monotonic()
        enemy = msg.enemy
        with self._telemetry_lock:
            self._telemetry['tracker'] = {
                'online': True,
                'ts': now,
                'id': msg.id,
                'type': msg.type,
                'armors_num': int(msg.armors_num),
                'match_state': int(msg.match_state),
                'lost_time': round(float(msg.lost_time), 3),
                'tracking': bool(enemy.tracking),
                'x': round(float(enemy.position.x), 3),
                'y': round(float(enemy.position.y), 3),
                'z': round(float(enemy.position.z), 3),
                'vx': round(float(enemy.velocity.x), 3),
                'vy': round(float(enemy.velocity.y), 3),
                'vz': round(float(enemy.velocity.z), 3),
                'xy_norm': round(float(enemy.xy_norm), 3),
                'v_xy_norm': round(float(enemy.v_xy_norm), 3),
                'orient_yaw': round(float(enemy.orient_yaw), 3),
                'v_yaw': round(float(enemy.v_yaw), 3),
                'radius_1': round(float(enemy.radius_1), 3),
                'radius_2': round(float(enemy.radius_2), 3),
            }

    def _send_cb(self, msg: SendData) -> None:
        now = time.monotonic()
        with self._telemetry_lock:
            self._telemetry['send'] = {
                'online': True,
                'ts': now,
                'yaw': round(float(msg.yaw), 3),
                'pitch': round(float(msg.pitch), 3),
                'enable_shoot': int(msg.enable_shoot),
                'aim_state': int(msg.aim_state),
                'enemy_number': int(msg.enemy_number),
                'priority': int(msg.priority),
                'attack_choice': int(msg.attack_choice),
            }

    def _recieve_cb(self, msg: RecieveData) -> None:
        now = time.monotonic()
        with self._telemetry_lock:
            self._telemetry['recieve'] = {
                'online': True,
                'ts': now,
                'yaw': round(float(msg.yaw), 3),
                'pitch': round(float(msg.pitch), 3),
                'roll': round(float(msg.roll), 3),
                'shoot_speed': round(float(msg.shoot_speed), 2),
                'current_color': int(msg.current_color),
                'game_state': int(msg.game_state),
                'on_shoot': int(msg.on_shoot),
                'mode': int(msg.mode),
            }

    def _solver_cb(self, msg: Anglesolver) -> None:
        now = time.monotonic()
        with self._telemetry_lock:
            self._telemetry['solver'] = {
                'online': True,
                'ts': now,
                'abs_angle': round(float(msg.abs_angle), 2),
                'gimbal_yaw_error': round(float(msg.gimbal_yaw_error), 3),
                'gimbal_pitch_error': round(float(msg.gimbal_pitch_error), 3),
                'predict_time': round(float(msg.predict_time), 4),
                'target_armor_index': int(msg.target_armor_index),
            }

    def _latency_cb(self, msg: Float64) -> None:
        now = time.monotonic()
        with self._telemetry_lock:
            self._telemetry['latency'] = {
                'online': True,
                'ts': now,
                'ms': round(float(msg.data), 2),
            }

    # ---- On-demand image subscription management ----

    def acquire_stream(self, topic: str) -> ImageStreamBuffer:
        with self._streams_lock:
            buf = self._streams.get(topic)
            if buf is None:
                buf = ImageStreamBuffer(topic)
                self._streams[topic] = buf
            with buf.condition:
                buf.viewer_count += 1
            return buf

    def release_stream(self, topic: str) -> None:
        with self._streams_lock:
            buf = self._streams.get(topic)
            if buf is not None:
                with buf.condition:
                    buf.viewer_count = max(0, buf.viewer_count - 1)

    def _sync_image_subscriptions(self) -> None:
        with self._streams_lock:
            items = list(self._streams.items())

        for topic, buf in items:
            with buf.condition:
                viewers = buf.viewer_count
                has_sub = buf.subscription is not None

            if viewers > 0 and not has_sub:
                sub = self.create_subscription(
                    CompressedImage,
                    topic,
                    lambda msg, b=buf: b.update(bytes(msg.data)),
                    qos_profile_sensor_data,
                )
                with buf.condition:
                    buf.subscription = sub
                self.get_logger().info(f'Subscribed to image stream: {topic}')
            elif viewers == 0 and has_sub:
                with buf.condition:
                    sub = buf.subscription
                    buf.subscription = None
                if sub is not None:
                    self.destroy_subscription(sub)
                    self.get_logger().info(f'Unsubscribed idle image stream: {topic}')

    def _discover_image_topics(self) -> None:
        try:
            topic_list = self.get_topic_names_and_types()
        except Exception:
            return
        found = list(self.configured_topics)
        for name, types in topic_list:
            if 'sensor_msgs/msg/CompressedImage' in types and name not in found:
                found.append(name)
        with self._streams_lock:
            self._discovered_image_topics = found

    def get_status_snapshot(self) -> dict:
        now = time.monotonic()
        timeout = 1.5
        with self._telemetry_lock:
            snap = {
                'program_mode': self._telemetry['program_mode'],
                'server_time': round(time.time(), 3),
            }
            for key in ('tracker', 'send', 'recieve', 'solver', 'latency'):
                entry = dict(self._telemetry[key])
                ts = entry.pop('ts', 0.0)
                entry['online'] = bool(ts > 0.0 and (now - ts) < timeout)
                snap[key] = entry

        with self._streams_lock:
            snap['topics'] = list(self._discovered_image_topics)
            snap['default_topic'] = self.default_image_topic
            snap['streams'] = {
                t: b.stats() for t, b in self._streams.items() if b.viewer_count > 0
            }
        return snap

    # ---- HTTP server ----

    def _start_http_server(self) -> ThreadingHTTPServer:
        node = self

        class ReusableThreadingHTTPServer(ThreadingHTTPServer):
            allow_reuse_address = True
            daemon_threads = True

        class VisualizerHandler(BaseHTTPRequestHandler):
            protocol_version = 'HTTP/1.1'

            def log_message(self, format, *args):
                # Suppress per-request stderr spam
                pass

            def do_GET(self):
                parsed = urlparse(self.path)
                path = parsed.path
                query = parse_qs(parsed.query)

                if path in ('/', '/index.html'):
                    self._serve_index()
                elif path == '/stream':
                    topic = query.get('topic', [node.default_image_topic])[0]
                    self._serve_mjpeg(topic)
                elif path == '/snapshot':
                    topic = query.get('topic', [node.default_image_topic])[0]
                    self._serve_snapshot(topic)
                elif path == '/events':
                    self._serve_sse()
                elif path == '/api/status':
                    self._serve_json(node.get_status_snapshot())
                else:
                    self.send_error(HTTPStatus.NOT_FOUND, 'Not Found')

            def _serve_index(self):
                body = node.index_html
                self.send_response(HTTPStatus.OK)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-cache')
                self.end_headers()
                self.wfile.write(body)

            def _serve_json(self, payload: dict):
                body = json.dumps(payload, ensure_ascii=False).encode('utf-8')
                self.send_response(HTTPStatus.OK)
                self.send_header('Content-Type', 'application/json; charset=utf-8')
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-cache')
                self.end_headers()
                self.wfile.write(body)

            def _serve_snapshot(self, topic: str):
                buf = node.acquire_stream(topic)
                try:
                    deadline = time.monotonic() + 2.0
                    frame = b''
                    with buf.condition:
                        while not buf.frame_bytes and time.monotonic() < deadline:
                            buf.condition.wait(timeout=0.2)
                        frame = buf.frame_bytes
                    if not frame:
                        self.send_error(HTTPStatus.SERVICE_UNAVAILABLE, 'No frame available yet')
                        return
                    self.send_response(HTTPStatus.OK)
                    self.send_header('Content-Type', 'image/jpeg')
                    self.send_header('Content-Length', str(len(frame)))
                    self.send_header('Cache-Control', 'no-cache')
                    self.end_headers()
                    self.wfile.write(frame)
                finally:
                    node.release_stream(topic)

            def _serve_mjpeg(self, topic: str):
                buf = node.acquire_stream(topic)
                self.send_response(HTTPStatus.OK)
                self.send_header('Age', '0')
                self.send_header('Cache-Control', 'no-cache, private')
                self.send_header('Pragma', 'no-cache')
                self.send_header(
                    'Content-Type', 'multipart/x-mixed-replace; boundary=frame'
                )
                self.end_headers()

                min_interval = (1.0 / node.max_fps) if node.max_fps > 0 else 0.0
                last_seq = -1
                last_sent = 0.0

                try:
                    while rclpy.ok():
                        with buf.condition:
                            buf.condition.wait_for(
                                lambda: buf.frame_seq != last_seq or not rclpy.ok(),
                                timeout=1.0,
                            )
                            if buf.frame_seq == last_seq or not buf.frame_bytes:
                                continue
                            frame = buf.frame_bytes
                            seq = buf.frame_seq

                        now = time.monotonic()
                        if min_interval > 0.0 and (now - last_sent) < min_interval:
                            continue

                        header = (
                            b'--frame\r\n'
                            b'Content-Type: image/jpeg\r\n'
                            + f'Content-Length: {len(frame)}\r\n\r\n'.encode('ascii')
                        )
                        self.wfile.write(header)
                        self.wfile.write(frame)
                        self.wfile.write(b'\r\n')
                        self.wfile.flush()
                        last_seq = seq
                        last_sent = now
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    node.release_stream(topic)

            def _serve_sse(self):
                self.send_response(HTTPStatus.OK)
                self.send_header('Content-Type', 'text/event-stream; charset=utf-8')
                self.send_header('Cache-Control', 'no-cache')
                self.send_header('Connection', 'keep-alive')
                self.end_headers()

                interval = 1.0 / node.status_rate
                try:
                    while rclpy.ok():
                        payload = json.dumps(
                            node.get_status_snapshot(), ensure_ascii=False
                        )
                        self.wfile.write(f'data: {payload}\n\n'.encode('utf-8'))
                        self.wfile.flush()
                        time.sleep(interval)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass

        httpd = ReusableThreadingHTTPServer((self.host, self.port), VisualizerHandler)
        thread = threading.Thread(target=httpd.serve_forever, daemon=True)
        thread.start()
        return httpd

    def shutdown(self) -> None:
        if self._httpd is not None:
            self._httpd.shutdown()
            self._httpd.server_close()
            self._httpd = None


def main(args=None):
    rclpy.init(args=args)
    node = WebVisualizerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
