"""
box_detector_node.py
--------------------

OpenCV-based target-box detector for the Greenswip Ackermann simulation.

The world contains one cube target and three decoys: sphere, capsule and
cylinder. All objects are dark enough to be extracted from the camera image, so
this node first builds a dark-object mask and then checks each contour using
simple geometric features.

Main idea:
- Cube/box: near-square bounding shape with good rectangularity.
- Cylinder/capsule: usually taller and therefore rejected by aspect ratio.
- Sphere: more circular and therefore rejected by circularity.

Publishes:
    /target_box                  Float32MultiArray [detected, error_x, area_ratio]
    /box_detector/debug_image     Image with candidate boxes drawn
    /box_detector/mask_image      Binary mask used for detection
    /box_detector/debug_text      Text summary for terminal/debugging
"""

import math
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray, String

# ── Thresholds ─────────────────────────────────────────────────────────────
DARK_THR       = 90
ROI_TOP        = 0.12
ROI_BOTTOM     = 0.83
MIN_AREA       = 300
MAX_AREA_RATIO = 0.30
MIN_ASPECT     = 0.75   # KEY: cylinder=0.69 fails, cube=1.36 passes
MAX_ASPECT     = 2.00
MAX_CIRC       = 0.82   # sphere rejection
MIN_EXTENT     = 0.60
MIN_RECT       = 0.88   # both cube+cylinder are ~0.94-0.95, but aspect gates cylinder first
MIN_CORNERS    = 2      # soft confirmation only
IMAGE_TOPIC    = '/camera/image_raw'


class BoxDetector(Node):
    def __init__(self):
        super().__init__('box_detector')
        self.bridge   = CvBridge()

        self.sub        = self.create_subscription(Image, IMAGE_TOPIC, self.cb, 10)
        self.target_pub = self.create_publisher(Float32MultiArray, '/target_box', 10)
        self.debug_pub  = self.create_publisher(Image, '/box_detector/debug_image', 10)
        self.mask_pub   = self.create_publisher(Image, '/box_detector/mask_image', 10)
        self.text_pub   = self.create_publisher(String, '/box_detector/debug_text', 10)

    # ── callback ────────────────────────────────────────────────────────────
    def cb(self, msg):
        frame   = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        H, W    = frame.shape[:2]
        gray    = cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (5,5), 0)
        mask    = self._mask(gray, H, W)
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        candidates = [r for cnt in cnts for r in [self._analyze(cnt, gray, W, H)] if r]
        accepted   = [r for r in candidates if r['ok']]
        best       = max(accepted, key=lambda r: r['score']) if accepted else None

        self._publish(frame, mask, best, candidates, W, H)

    # ── mask ────────────────────────────────────────────────────────────────
    def _mask(self, gray, H, W):
        mask = cv2.inRange(gray, 0, DARK_THR)
        roi  = np.zeros_like(mask)
        roi[int(ROI_TOP*H):int(ROI_BOTTOM*H), :] = 255
        mask = cv2.bitwise_and(mask, roi)
        k    = np.ones((3,3), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,  k, iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k, iterations=2)
        return mask

    # ── shape analysis ───────────────────────────────────────────────────────
    def _analyze(self, cnt, gray, W, H):
        area = cv2.contourArea(cnt)
        if area < MIN_AREA:
            return None

        x, y, w, h = cv2.boundingRect(cnt)
        if w < 12 or h < 12:
            return None

        asp        = w / float(h)
        area_ratio = area / float(W * H)
        extent     = area / float(w * h)
        perim      = cv2.arcLength(cnt, True)
        circ       = 4*math.pi*area / (perim*perim) if perim > 1 else 0.0
        rot        = cv2.minAreaRect(cnt)
        rot_area   = rot[1][0] * rot[1][1]
        rect       = area / rot_area if rot_area > 1 else 0.0
        approx     = cv2.approxPolyDP(cnt, 0.03*perim, True)
        n_vert     = len(approx)
        corners    = self._corners(gray, x, y, w, h, W, H)

        # ── rejection cascade ──────────────────────────────────────────────
        if area_ratio > MAX_AREA_RATIO:
            reason = f'HUGE area_ratio={area_ratio:.2f}'
        elif asp < MIN_ASPECT:
            reason = f'TALL asp={asp:.2f} → cylinder/capsule'
        elif asp > MAX_ASPECT:
            reason = f'WIDE asp={asp:.2f}'
        elif circ > MAX_CIRC:
            reason = f'SPHERE circ={circ:.2f}'
        elif extent < MIN_EXTENT:
            reason = f'LOW extent={extent:.2f}'
        elif rect < MIN_RECT:
            reason = f'LOW rect={rect:.2f}'
        elif n_vert < 4:
            reason = f'FEW verts={n_vert}'
        elif corners < MIN_CORNERS:
            reason = f'FEW corners={corners}'
        else:
            reason = 'ok'

        ok = (reason == 'ok')

        # ── score ──────────────────────────────────────────────────────────
        asp_score    = max(0.0, 1.0 - abs(asp - 1.3) / 0.8)
        size_score   = min(area / 4000.0, 1.0)
        corner_score = min(corners / 6.0, 1.0)
        vert_score   = 1.0 - min(abs(n_vert - 4) / 4.0, 1.0)
        score = (
            5.0 * rect         +
            3.0 * asp_score    +
            2.0 * corner_score +
            1.0 * vert_score   +
            1.0 * size_score   -
            2.0 * circ
        )

        return dict(
            ok=ok, reason=reason, score=score,
            cnt=cnt, x=x, y=y, w=w, h=h,
            asp=asp, rect=rect, circ=circ,
            extent=extent, corners=corners,
            n_vert=n_vert, area=area, area_ratio=area_ratio,
        )

    # ── corner counting ──────────────────────────────────────────────────────
    def _corners(self, gray, x, y, w, h, W, H):
        p   = 4
        roi = gray[max(0,y-p):min(H,y+h+p), max(0,x-p):min(W,x+w+p)]
        if roi.size < 25:
            return 0
        pts = cv2.goodFeaturesToTrack(
            roi, maxCorners=12, qualityLevel=0.015,
            minDistance=max(4, int(0.12*min(w,h))))
        return 0 if pts is None else len(pts)

    # ── publish ──────────────────────────────────────────────────────────────
    def _publish(self, frame, mask, best, candidates, W, H):
        debug = frame.copy()

        for r in candidates:
            col = (0,255,0) if r['ok'] else (0,0,255)
            cv2.rectangle(debug, (r['x'],r['y']),
                          (r['x']+r['w'], r['y']+r['h']), col, 1)
            cv2.putText(debug, r['reason'][:32],
                        (r['x'], max(12, r['y']-3)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.30, col, 1)

        out = Float32MultiArray()
        if best is None:
            out.data = [0.0, 0.0, 0.0]
            cv2.putText(debug, 'NO BOX', (10,28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,0,255), 2)
        else:
            cx      = best['x'] + best['w'] / 2.0
            cy      = best['y'] + best['h'] / 2.0
            error_x = (cx - W/2.0) / (W/2.0)
            area_r  = float(best['w']*best['h']) / float(W*H)
            out.data = [1.0, float(error_x), float(area_r)]

            cv2.drawContours(debug, [best['cnt']], -1, (0,255,0), 2)
            cv2.rectangle(debug,
                          (best['x'], best['y']),
                          (best['x']+best['w'], best['y']+best['h']), (0,255,0), 2)
            cv2.circle(debug, (int(cx), int(cy)), 5, (0,255,0), -1)
            cv2.putText(debug,
                f"BOX err={error_x:.2f} asp={best['asp']:.2f} "
                f"rect={best['rect']:.2f} corners={best['corners']}",
                (10,24), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0,255,0), 1)

        self.target_pub.publish(out)
        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(debug, 'bgr8'))
        self.mask_pub.publish(self.bridge.cv2_to_imgmsg(mask, 'mono8'))

        lines = []
        if best is None:
            lines.append('selected: NONE')
        else:
            lines.append(
                f"selected: asp={best['asp']:.2f} rect={best['rect']:.2f} "
                f"corners={best['corners']} score={best['score']:.1f}")
        lines.append('candidates:')
        for i, r in enumerate(sorted(candidates, key=lambda r: r['area'], reverse=True)[:8]):
            lines.append(
                f"  {i}: {r['reason']} | asp={r['asp']:.2f} rect={r['rect']:.2f} "
                f"circ={r['circ']:.2f} corners={r['corners']} "
                f"v={r['n_vert']} area={r['area']:.0f}")
        txt = '\n'.join(lines)
        m = String(); m.data = txt
        self.text_pub.publish(m)



def main():
    rclpy.init()
    rclpy.spin(BoxDetector())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
