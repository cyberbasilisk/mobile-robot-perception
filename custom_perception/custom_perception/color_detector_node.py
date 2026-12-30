#!/usr/bin/env python3
"""
color_detector_node

Classical (non-learned) detector: finds the largest blob of a target color in
the camera image using HSV thresholding.

  Subscribes:  /camera/image_raw      (sensor_msgs/Image)
  Publishes:   /detections            (vision_msgs/Detection2DArray)
               /detections/image      (sensor_msgs/Image, annotated, for RViz)

Detections use the standard vision_msgs type on purpose: a YOLO node can
publish the same message later, and anything consuming /detections will not
care which detector produced it.
"""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import (Detection2D, Detection2DArray,
                             ObjectHypothesisWithPose)

# OpenCV hue runs 0-179. Red wraps around 0, so it needs two ranges.
COLOR_RANGES = {
    'red': [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (179, 255, 255))],
    'green': [((40, 80, 50), (80, 255, 255))],
    'blue': [((100, 120, 50), (130, 255, 255))],
}


def find_blob(bgr, color, min_area):
    """Return (x, y, w, h, area) of the largest blob of `color`, or None."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = None
    for lo, hi in COLOR_RANGES[color]:
        part = cv2.inRange(hsv, np.array(lo), np.array(hi))
        mask = part if mask is None else cv2.bitwise_or(mask, part)
    # Remove specks of noise
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(
        mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    biggest = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(biggest)
    if area < min_area:
        return None
    x, y, w, h = cv2.boundingRect(biggest)
    return x, y, w, h, area


def image_msg_to_bgr(msg):
    """Convert a rgb8/bgr8 sensor_msgs/Image to a BGR numpy array (no cv_bridge)."""
    if msg.encoding not in ('rgb8', 'bgr8'):
        return None
    rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    img = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    if msg.encoding == 'rgb8':
        img = img[:, :, ::-1]
    return np.ascontiguousarray(img)


class ColorDetector(Node):

    def __init__(self):
        super().__init__('color_detector_node')

        self.declare_parameter('target_color', 'red')
        self.declare_parameter('min_area', 150.0)   # pixels^2
        self.color = self.get_parameter('target_color').value
        self.min_area = self.get_parameter('min_area').value

        if self.color not in COLOR_RANGES:
            raise ValueError(
                f"target_color must be one of {list(COLOR_RANGES)}, got '{self.color}'")

        self.sub = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback,
            qos_profile_sensor_data)
        self.det_pub = self.create_publisher(Detection2DArray, '/detections', 10)
        self.img_pub = self.create_publisher(Image, '/detections/image', 10)

        self.get_logger().info(
            f"color_detector_node started (target_color={self.color}, "
            f"min_area={self.min_area})")

    def image_callback(self, msg: Image):
        bgr = image_msg_to_bgr(msg)
        if bgr is None:
            self.get_logger().warn(
                f"Unsupported image encoding '{msg.encoding}'",
                throttle_duration_sec=5.0)
            return

        blob = find_blob(bgr, self.color, self.min_area)

        out = Detection2DArray()
        out.header = msg.header

        if blob is not None:
            x, y, w, h, area = blob
            det = Detection2D()
            det.header = msg.header

            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = f'{self.color}_object'
            # Crude confidence: how much of the bounding box the blob fills.
            hyp.hypothesis.score = float(min(1.0, area / float(w * h)))
            det.results.append(hyp)

            det.bbox.center.position.x = float(x + w / 2.0)
            det.bbox.center.position.y = float(y + h / 2.0)
            det.bbox.size_x = float(w)
            det.bbox.size_y = float(h)
            out.detections.append(det)

            cv2.rectangle(bgr, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.putText(bgr, f'{self.color}', (x, max(15, y - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        self.det_pub.publish(out)

        annotated = Image()
        annotated.header = msg.header
        annotated.height, annotated.width = bgr.shape[:2]
        annotated.encoding = 'bgr8'
        annotated.step = annotated.width * 3
        annotated.data = bgr.tobytes()
        self.img_pub.publish(annotated)


def main(args=None):
    rclpy.init(args=args)
    node = ColorDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
