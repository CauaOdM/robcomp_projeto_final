"""Utilitário interativo com trackbars OpenCV para ajustar máscaras HSV no laboratório."""

from __future__ import annotations

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage

from projeto_final.core.config import load_project_config


class CalibradorHSVNode(Node):
    def __init__(self) -> None:
        super().__init__('calibrar_hsv_node')
        self.declare_parameter('robot_mode', 'real')
        self.declare_parameter('camera_topic', '')

        robot_mode = str(self.get_parameter('robot_mode').value)
        cfg = load_project_config(robot_mode=robot_mode)
        topic = str(self.get_parameter('camera_topic').value) or cfg.topics.camera_compressed

        self.bridge = CvBridge()
        self.latest_bgr = None

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub = self.create_subscription(CompressedImage, topic, self._cb, qos)
        self.get_logger().info(f'Calibrador HSV inscrito em {topic}. Pressione "p" para imprimir JSON ou "q" para sair.')

    def _cb(self, msg: CompressedImage) -> None:
        self.latest_bgr = self.bridge.compressed_imgmsg_to_cv2(msg, 'bgr8')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CalibradorHSVNode()

    win = 'Calibrar HSV (p=imprimir, q=sair)'
    cv2.namedWindow(win)
    # Valores iniciais da linha amarela da APS 7
    cv2.createTrackbar('H_min', win, 18, 179, lambda _: None)
    cv2.createTrackbar('S_min', win, 80, 255, lambda _: None)
    cv2.createTrackbar('V_min', win, 60, 255, lambda _: None)
    cv2.createTrackbar('H_max', win, 38, 179, lambda _: None)
    cv2.createTrackbar('S_max', win, 255, 255, lambda _: None)
    cv2.createTrackbar('V_max', win, 255, 255, lambda _: None)

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.latest_bgr is None:
                continue

            h_min = cv2.getTrackbarPos('H_min', win)
            s_min = cv2.getTrackbarPos('S_min', win)
            v_min = cv2.getTrackbarPos('V_min', win)
            h_max = cv2.getTrackbarPos('H_max', win)
            s_max = cv2.getTrackbarPos('S_max', win)
            v_max = cv2.getTrackbarPos('V_max', win)

            hsv = cv2.cvtColor(node.latest_bgr, cv2.COLOR_BGR2HSV)
            low = np.array([h_min, s_min, v_min], dtype=np.uint8)
            high = np.array([h_max, s_max, v_max], dtype=np.uint8)
            mask = cv2.inRange(hsv, low, high)
            masked = cv2.bitwise_and(node.latest_bgr, node.latest_bgr, mask=mask)

            preview = np.hstack([node.latest_bgr, masked])
            cv2.imshow(win, preview)
            key = cv2.waitKey(1) & 0xFF
            if key == ord('p'):
                print(f'low: [{h_min}, {s_min}, {v_min}], high: [{h_max}, {s_max}, {v_max}]')
            elif key == ord('q'):
                break
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
