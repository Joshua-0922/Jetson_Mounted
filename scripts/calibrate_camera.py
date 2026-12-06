#!/usr/bin/env python3
"""Interactive checkerboard calibration for /camera/image_raw.

Move the board around; a sample is captured automatically whenever the board
is held still in a pose that differs from the ones already collected. Views are
saved under <out>/images and reloaded on the next run, so a session can be
continued. Result: <out>/imx219_calibration.yaml (camera_info format).

Keys:  c calibrate + save | u undo last sample | q/ESC quit

Usage (cols/rows = INNER corners, square in metres):
  calibrate_camera.py --square 0.0294                      # collect views, then 'c'
  calibrate_camera.py --square 0.0294 --focal-from-distance 4.485
        # board fronto-parallel at a measured distance -> prints fx, fy
  calibrate_camera.py --square 0.0294 --headless --fix-focal 1064.34 1061.56
        # recompute from the saved views with the focal length held fixed

When the board is small in the image the focal length is poorly constrained by
the views alone (it trades off against distortion). Measure it directly with
--focal-from-distance and pass it back with --fix-focal.
"""
import argparse
import glob
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

MIN_SAMPLES = 25


class Grabber(Node):
    def __init__(self, topic):
        super().__init__('calibrate')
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

    def take(self):
        with self.lock:
            f, self.frame = self.frame, None
        return f


def put(img, text, org, scale=0.8, color=(255, 255, 255)):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 5, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 2, cv2.LINE_AA)


def describe(corners, pat, w, h):
    """Pose signature: centre x, centre y, size, skew (all roughly 0..1)."""
    c = corners.reshape(pat[1], pat[0], 2)
    tl, tr, bl, br = c[0, 0], c[0, -1], c[-1, 0], c[-1, -1]
    cx, cy = c.mean(axis=(0, 1))
    top, bot = np.linalg.norm(tr - tl), np.linalg.norm(br - bl)
    left, right = np.linalg.norm(bl - tl), np.linalg.norm(br - tr)
    size = np.sqrt(cv2.contourArea(np.float32([tl, tr, br, bl])) / (w * h))
    skew_h = (top - bot) / max(top, bot)
    skew_v = (left - right) / max(left, right)
    return np.array([cx / w, cy / h, size * 2, skew_h * 2, skew_v * 2])


def refine(gray, corners, pat, crit):
    """Accurate corners for calibration: SB detector, else cornerSubPix."""
    ok, c = cv2.findChessboardCornersSB(gray, pat, flags=cv2.CALIB_CB_ACCURACY)
    if ok:
        c = c.astype(np.float32)
        if np.linalg.norm(c[0] - corners[0]) > np.linalg.norm(c[-1] - corners[0]):
            c = c[::-1].copy()  # keep the same corner order as the live detector
        return c
    return cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), crit)


def calibrate(objp, obj_pts, img_pts, size, fix_focal=None):
    # Start from a sensible guess: without it the solver lands in local minima
    # (focal length and distortion trade off when the board is small in view).
    flags = cv2.CALIB_FIX_K3 | cv2.CALIB_USE_INTRINSIC_GUESS
    K0 = np.array([[1050., 0, size[0] / 2], [0, 1050., size[1] / 2], [0, 0, 1]])
    if fix_focal:
        K0[0, 0], K0[1, 1] = fix_focal
        flags |= cv2.CALIB_FIX_FOCAL_LENGTH
    D0 = np.array([-0.3, 0.1, 0, 0, 0.])
    rms, K, D, rvecs, tvecs = cv2.calibrateCamera(
        [objp] * len(obj_pts), img_pts, size, K0, D0, flags=flags)
    errs = []
    for i in range(len(img_pts)):
        proj, _ = cv2.projectPoints(objp, rvecs[i], tvecs[i], K, D)
        errs.append(float(np.sqrt(np.mean(np.sum((proj - img_pts[i]) ** 2, axis=2)))))
    return rms, K, D, errs


def save_yaml(path, K, D, size, rms, n, note=''):
    w, h = size
    P = np.zeros((3, 4)); P[:3, :3] = K
    R = np.eye(3)
    fmt = lambda a: ', '.join(f'{v:.8g}' for v in np.asarray(a).ravel())
    with open(path, 'w') as f:
        f.write(f'# rms reprojection error: {rms:.4f} px, {n} views\n')
        if note:
            f.write(f'# {note}\n')
        f.write(f'image_width: {w}\nimage_height: {h}\ncamera_name: imx219\n')
        f.write(f'camera_matrix:\n  rows: 3\n  cols: 3\n  data: [{fmt(K)}]\n')
        f.write('distortion_model: plumb_bob\n')
        f.write(f'distortion_coefficients:\n  rows: 1\n  cols: 5\n  data: [{fmt(D.ravel()[:5])}]\n')
        f.write(f'rectification_matrix:\n  rows: 3\n  cols: 3\n  data: [{fmt(R)}]\n')
        f.write(f'projection_matrix:\n  rows: 3\n  cols: 4\n  data: [{fmt(P)}]\n')


def calibrate_and_save(objp, img_pts, size, out_dir, fix_focal):
    rms, K, D, errs = calibrate(objp, img_pts, img_pts, size, fix_focal)
    # drop clear outlier views and refit once
    keep = [i for i, e in enumerate(errs) if e < max(1.0, 3 * np.median(errs))]
    if 8 <= len(keep) < len(errs):
        pts = [img_pts[i] for i in keep]
        rms, K, D, errs = calibrate(objp, pts, pts, size, fix_focal)
    out = os.path.join(out_dir, 'imx219_calibration.yaml')
    note = (f'focal length held fixed at fx {fix_focal[0]:.2f} fy {fix_focal[1]:.2f} '
            '(known-distance measurement)' if fix_focal else '')
    save_yaml(out, K, D, size, rms, len(errs), note)
    print(f'\nviews used: {len(errs)}  rms: {rms:.4f} px')
    print('K =\n', np.array2string(K, precision=3, suppress_small=True))
    print('D =', np.array2string(D.ravel(), precision=5, suppress_small=True))
    print('saved:', out, flush=True)
    return rms, K


def focal_from_distance(node, pat, square, dist, n=10):
    """fx, fy from a fronto-parallel board at a measured distance (near the image centre)."""
    sx, sy = [], []
    t0 = time.time()
    while len(sx) < n and time.time() - t0 < 60:
        img = node.take()
        if img is None:
            time.sleep(0.01)
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        ok, c = cv2.findChessboardCornersSB(
            gray, pat, flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
        if not ok:
            continue
        c = c.reshape(pat[1], pat[0], 2)
        sx.append(np.linalg.norm(np.diff(c, axis=1), axis=2).mean())
        sy.append(np.linalg.norm(np.diff(c, axis=0), axis=2).mean())
    if len(sx) < n:
        print('board not detected')
        return
    px, py = np.mean(sx), np.mean(sy)
    print(f'px/square: {px:.4f} x {py:.4f}  (std {np.std(sx):.4f}, {np.std(sy):.4f}, {n} frames)')
    print(f'fx = {px * dist / square:.2f}   fy = {py * dist / square:.2f}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/camera/image_raw')
    ap.add_argument('--cols', type=int, default=10)
    ap.add_argument('--rows', type=int, default=7)
    ap.add_argument('--square', type=float, required=True,
                    help='square size in metres - measure it with a ruler')
    ap.add_argument('--out', default=os.path.expanduser('~/calib'),
                    help='folder for images/ and the result YAML')
    ap.add_argument('--fix-focal', type=float, nargs=2, metavar=('FX', 'FY'),
                    help='hold the focal length at this value (px)')
    ap.add_argument('--focal-from-distance', type=float, metavar='METRES',
                    help='measure fx, fy from a fronto-parallel board at this distance and exit')
    ap.add_argument('--headless', action='store_true',
                    help='recompute from the saved views and exit (no camera, no window)')
    args = ap.parse_args()
    pat = (args.cols, args.rows)

    objp = np.zeros((pat[0] * pat[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0:pat[0], 0:pat[1]].T.reshape(-1, 2) * args.square

    img_dir = os.path.join(args.out, 'images')
    os.makedirs(img_dir, exist_ok=True)
    if not args.headless:
        rclpy.init()
        node = Grabber(args.topic)
        spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
        spin_thread.start()
    if args.focal_from_distance:
        focal_from_distance(node, pat, args.square, args.focal_from_distance)
        os._exit(0)

    img_pts, sigs, hulls = [], [], []
    last_corners, still_since = None, None
    flash_until, status = 0.0, ''
    size = None
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)
    det_flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE

    # resume: reload views saved by an earlier run
    for f in sorted(glob.glob(os.path.join(img_dir, 'view_*.png'))):
        g = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        ok, c = cv2.findChessboardCorners(g, pat, flags=det_flags)
        if not ok:
            os.remove(f)
            continue
        c = refine(g, c, pat, crit)
        hh, ww = g.shape
        size = (ww, hh)
        img_pts.append(c)
        sigs.append(describe(c, pat, ww, hh))
        cc = c.reshape(pat[1], pat[0], 2)
        hulls.append(np.int32([cc[0, 0], cc[0, -1], cc[-1, -1], cc[-1, 0]]))
    next_id = len(glob.glob(os.path.join(img_dir, 'view_*.png'))) + 1
    print(f'resumed with {len(img_pts)} saved views', flush=True)
    if args.headless:
        calibrate_and_save(objp, img_pts, size, args.out, args.fix_focal)
        return
    win = 'calibrate'
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)

    while rclpy.ok():
        img = node.take()
        if img is not None:
            h, w = img.shape[:2]
            size = (w, h)
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            ok, corners = cv2.findChessboardCorners(
                gray, pat, flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
                | cv2.CALIB_CB_FAST_CHECK)
            view = img.copy()

            # coverage so far
            if hulls:
                cov = view.copy()
                for hull in hulls:
                    cv2.fillConvexPoly(cov, hull, (0, 200, 0))
                view = cv2.addWeighted(cov, 0.25, view, 0.75, 0)

            hint = 'board not found'
            if ok:
                corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), crit)
                cv2.drawChessboardCorners(view, pat, corners, ok)
                sig = describe(corners, pat, w, h)
                now = time.time()
                moved = (last_corners is None or
                         np.abs(corners - last_corners).max() > 2.0)
                last_corners = corners
                if moved:
                    still_since = now
                novel = (not sigs or
                         min(np.abs(sig - s).max() for s in sigs) > 0.08)
                if not novel:
                    hint = 'pose already captured - move / tilt the board'
                elif now - still_since < 0.5:
                    hint = 'hold still...'
                else:
                    corners = refine(gray, corners, pat, crit)
                    img_pts.append(corners)
                    sigs.append(sig)
                    c = corners.reshape(pat[1], pat[0], 2)
                    hulls.append(np.int32([c[0, 0], c[0, -1], c[-1, -1], c[-1, 0]]))
                    while os.path.exists(os.path.join(img_dir, f'view_{next_id:03d}.png')):
                        next_id += 1
                    cv2.imwrite(os.path.join(img_dir, f'view_{next_id:03d}.png'), img)
                    print(f'captured view {len(img_pts)}', flush=True)
                    flash_until = now + 0.15
                    hint = 'captured'
            else:
                last_corners = None

            if time.time() < flash_until:
                view = cv2.addWeighted(view, 0.5, np.full_like(view, 255), 0.5, 0)
            n = len(img_pts)
            put(view, f'samples {n}/{MIN_SAMPLES}', (15, 40), 1.1,
                (0, 255, 0) if n >= MIN_SAMPLES else (0, 255, 255))
            put(view, hint, (15, 80))
            put(view, 'c: calibrate   u: undo   q: quit', (15, h - 45), 0.7)
            if status:
                put(view, status, (15, h - 15), 0.7, (0, 255, 0))
            cv2.imshow(win, view)

        k = cv2.waitKey(10) & 0xFF
        if k in (ord('q'), 27):
            break
        if k == ord('u') and img_pts:
            img_pts.pop(); sigs.pop(); hulls.pop()
            files = sorted(glob.glob(os.path.join(img_dir, 'view_*.png')))
            if files:
                os.remove(files[-1])
        if k == ord('c'):
            if len(img_pts) < 8:
                status = 'need at least 8 samples'
                continue
            rms, K = calibrate_and_save(objp, img_pts, size, args.out, args.fix_focal)
            status = (f'rms {rms:.3f}px  fx {K[0, 0]:.1f} fy {K[1, 1]:.1f} '
                      f'cx {K[0, 2]:.1f} cy {K[1, 2]:.1f}  -> saved')

    cv2.destroyAllWindows()
    try:
        rclpy.shutdown()
    except Exception:
        pass
    spin_thread.join(timeout=2.0)
    os._exit(0)


if __name__ == '__main__':
    main()
