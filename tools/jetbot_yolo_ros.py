#!/usr/bin/env python3
"""YOLO detection subscriber for ROS 2 Humble / Webots, without motor control.

Input: sensor_msgs/Image. Outputs: annotated Image and timestamped JSON String.
One inference worker; latest-frame sampling with no accumulating image queue.
No LiDAR association, object distances, map labels, SLAM or navigation here.
"""
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
import json
from pathlib import Path
import time

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from ultralytics import YOLO


TARGET_CLASSES = {
    'person', 'chair', 'dining table', 'laptop', 'tv',
    'book', 'clock', 'backpack', 'bottle', 'potted plant',
}


def infer_frame(model, image_bgr, class_ids, image_size, confidence):
    """Worker function: receives pixels only; never calls ROS or Webots APIs."""
    result = model.predict(source=image_bgr, classes=class_ids,
                           imgsz=image_size, conf=confidence,
                           device='cpu', verbose=False)[0]
    detections = []
    if result.boxes is not None:
        for box in result.boxes:
            class_id = int(box.cls[0].item())
            x1, y1, x2, y2 = [float(v) for v in box.xyxy[0].tolist()]
            detections.append({
                'class_id': class_id, 'class_name': str(model.names[class_id]),
                'confidence': float(box.conf[0].item()),
                'bbox_xyxy_pixels': [x1, y1, x2, y2],
            })
    return result.plot(), detections


class JetBotYolo(Node):
    def __init__(self):
        super().__init__('jetbot_yolo')
        self.declare_parameter('image_topic', '/JetBot/camera/image_color')
        self.declare_parameter('model_path', str(Path.home() / 'jetbot_slam_ws/models/yolov8n.pt'))
        self.declare_parameter('confidence', 0.25)
        self.declare_parameter('image_size', 640)
        self.declare_parameter('detect_interval_wall', 0.5)
        self.declare_parameter('show_window', True)
        self.declare_parameter('frame_timeout_wall', 3.0)
        self.bridge = CvBridge()
        path = Path(self.get_parameter('model_path').value).expanduser()
        if not path.is_file():
            raise FileNotFoundError(f'Missing model: {path}. Download/copy model before starting.')
        self.model = YOLO(str(path))
        names = self.model.names
        items = names.items() if hasattr(names, 'items') else enumerate(names)
        self.class_ids = [int(i) for i, name in items if name in TARGET_CLASSES]
        if not self.class_ids:
            raise ValueError('Model has no requested classroom classes. Check model.names.')
        self.confidence = float(self.get_parameter('confidence').value)
        self.image_size = int(self.get_parameter('image_size').value)
        self.interval = float(self.get_parameter('detect_interval_wall').value)
        self.frame_timeout = float(self.get_parameter('frame_timeout_wall').value)
        if not 0 < self.confidence <= 1 or self.image_size <= 0 or self.interval <= 0 or self.frame_timeout <= 0:
            raise ValueError('Invalid confidence, image size or timing parameters')
        self.show_window = bool(self.get_parameter('show_window').value)
        self.image_pub = self.create_publisher(Image, '/jetbot/detections/image', 1)
        self.json_pub = self.create_publisher(String, '/jetbot/detections/json', 10)
        self.latest = None
        self.latest_seq = 0
        self.submitted_seq = 0
        self.received_wall = None
        self.last_submit = -float('inf')
        self.last_warning = -float('inf')
        self.pending = None
        self.pending_header = None
        self.pending_shape = None
        self.pending_seq = None
        self.pending_start = None
        self.stop_requested = False
        self.subscription = self.create_subscription(
            Image, self.get_parameter('image_topic').value, self.on_image,
            qos_profile_sensor_data)
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='yolo')
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.05, self.tick, clock=self.wall_clock)
        self.get_logger().info(
            f'READY: model={path}; input={self.get_parameter("image_topic").value}. '
            'No motor commands. q/Esc stops detection only; it does NOT stop the robot.')
        self.get_logger().info('Classes: ' + ', '.join(sorted(TARGET_CLASSES)))

    def on_image(self, message):
        # Single-threaded ROS executor: only callbacks access these fields.
        self.latest = message
        self.latest_seq += 1
        self.received_wall = time.monotonic()

    def tick(self):
        wall = time.monotonic()
        if self.pending is not None and self.pending.done():
            annotated, detections = self.pending.result()
            elapsed = wall - self.pending_start
            # Header belongs to the input frame, not the robot's current pose.
            output = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
            output.header = self.pending_header
            self.image_pub.publish(output)
            stamp = self.pending_header.stamp
            message = String()
            message.data = json.dumps({
                'sequence': self.pending_seq,
                'stamp': {'sec': stamp.sec, 'nanosec': stamp.nanosec},
                'frame_id': self.pending_header.frame_id,
                'image_width': self.pending_shape[1],
                'image_height': self.pending_shape[0],
                'processing_wall_s': elapsed,
                'detections': detections,
            }, ensure_ascii=False)
            self.json_pub.publish(message)
            labels = ', '.join(f"{d['class_name']} {d['confidence']:.2f}" for d in detections)
            self.get_logger().info(
                f'capture={stamp.sec + stamp.nanosec * 1e-9:.2f}s '
                f'| {labels or "no detection"} | processing={elapsed:.2f}s')
            if self.show_window:
                try:
                    shown = annotated.copy()
                    cv2.putText(shown, f'capture t={stamp.sec + stamp.nanosec * 1e-9:.2f}s',
                                (5, max(15, shown.shape[0] - 8)),
                                cv2.FONT_HERSHEY_SIMPLEX, .4, (0, 255, 255), 1)
                    cv2.imshow('JetBot YOLO - q stops detection only', shown)
                except cv2.error as error:
                    self.show_window = False
                    self.get_logger().warning(f'GUI unavailable; output topics still active: {error}')
            self.pending = None

        if self.show_window:
            try:
                if cv2.waitKey(1) & 0xFF in (ord('q'), 27):
                    self.stop_requested = True
            except cv2.error:
                self.show_window = False
        if self.stop_requested:
            return
        if self.received_wall is None or wall - self.received_wall > self.frame_timeout:
            if wall - self.last_warning > 3.0:
                self.get_logger().warning('WAIT_CAMERA: no recent frame; check input topic and Webots Play.')
                self.last_warning = wall
            return
        if self.pending is not None or wall - self.last_submit < self.interval:
            return
        if self.latest_seq == self.submitted_seq:
            return
        message = self.latest
        image = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8').copy()
        self.pending_header = deepcopy(message.header)
        self.pending_shape = image.shape
        self.pending_seq = self.latest_seq
        self.submitted_seq = self.latest_seq
        self.pending_start = wall
        self.last_submit = wall
        self.pending = self.pool.submit(infer_frame, self.model, image,
                                        self.class_ids, self.image_size, self.confidence)

    def close(self):
        self.timer.cancel()
        self.pool.shutdown(wait=True)
        try:
            cv2.destroyAllWindows()
        except cv2.error:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = JetBotYolo()
        while rclpy.ok() and not node.stop_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
