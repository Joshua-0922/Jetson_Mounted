#!/usr/bin/env python3
"""Live focus helper for /camera/image_raw.

Shows the camera image with a sharpness score (variance of Laplacian on the
centre ROI) in the top-left. Turn the lens until the score peaks.

Keys:  q/ESC quit | r reset peak | +/- grow/shrink ROI
"""
import sys
import threading

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


def sharpness(gray):
    return float(cv2.Laplacian(gray, cv2.CV_64F).var())


class FocusViewer(Node):
    def __init__(self, topic):
        super().__init__('focus_viewer')
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                         reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, topic, self.cb, qos)
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.frame = None

    def cb(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        with self.lock:
            self.frame = img


def put(img, text, org, scale, color):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 6, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 2, cv2.LINE_AA)


def main():
    topic = sys.argv[1] if len(sys.argv) > 1 else '/camera/image_raw'
    rclpy.init()
    node = FocusViewer(topic)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    win = 'focus'
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    roi_frac = 0.33          # ROI side as a fraction of the image
    ema, peak = None, 0.0
    hist = []                # recent scores for the graph

    while rclpy.ok():
        with node.lock:
            img = None if node.frame is None else node.frame.copy()
            node.frame = None
        if img is not None:
            h, w = img.shape[:2]
            rw, rh = int(w * roi_frac), int(h * roi_frac)
            x0, y0 = (w - rw) // 2, (h - rh) // 2
            gray = cv2.cvtColor(img[y0:y0 + rh, x0:x0 + rw], cv2.COLOR_BGR2GRAY)
            s = sharpness(gray)
            ema = s if ema is None else 0.7 * ema + 0.3 * s
            peak = max(peak, ema)
            hist = (hist + [ema])[-200:]

            ratio = ema / peak if peak > 0 else 0.0
            color = (0, 255, 0) if ratio > 0.95 else (0, 255, 255) if ratio > 0.8 else (0, 0, 255)
            cv2.rectangle(img, (x0, y0), (x0 + rw, y0 + rh), color, 2)

            put(img, f'{ema:8.1f}', (15, 60), 1.8, color)
            put(img, f'peak {peak:.1f}  ({ratio * 100:5.1f}%)', (15, 105), 0.9, (255, 255, 255))
            put(img, f'{w}x{h}  ROI {int(roi_frac * 100)}%', (15, 140), 0.7, (200, 200, 200))

            # score history graph (bottom-left)
            gw, gh = 300, 80
            gx, gy = 15, h - gh - 15
            cv2.rectangle(img, (gx, gy), (gx + gw, gy + gh), (40, 40, 40), -1)
            if peak > 0 and len(hist) > 1:
                pts = np.array([[gx + int(i * gw / 199), gy + gh - int(v / peak * (gh - 4))]
                                for i, v in enumerate(hist)], np.int32)
                cv2.polylines(img, [pts], False, (0, 255, 0), 2)

            cv2.imshow(win, img)

        k = cv2.waitKey(10) & 0xFF
        if k in (ord('q'), 27):
            break
        if k == ord('r'):
            peak, hist = 0.0, []
        elif k in (ord('+'), ord('=')):
            roi_frac = min(1.0, roi_frac + 0.05); peak, hist = 0.0, []
        elif k == ord('-'):
            roi_frac = max(0.1, roi_frac - 0.05); peak, hist = 0.0, []
        if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
            break

    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
