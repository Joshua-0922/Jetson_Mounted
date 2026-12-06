"""Flight recorder: saves camera frames + PX4 state to disk on command.

Recording is off until it is started by
  * the service  ~/start  (std_srvs/Trigger), e.g. `ros2 run flight_recorder recorder_ctl start`
  * autostart:=true (starts as soon as the node is up), or
  * record_on_arm:=true (starts on PX4 arm, stops on disarm; for RC flights).
It stops on ~/stop, on disarm (record_on_arm), when free disk space falls
below min_free_gb, or when the node shuts down (the session is always closed).

Session layout  <output_dir>/<YYYYmmdd_HHMMSS[_tag]>/
  images/000000.jpg ...   frames (header.stamp = sensor start-of-frame, see imx219_camera)
  frames.csv              one row per saved frame + latest PX4 odometry at receive time
  odometry.csv            every /fmu/out/vehicle_odometry message (100 Hz) for interpolation
  vehicle_status.csv      arming / nav_state changes
  camera_info.yaml        intrinsics of the stream (if published)
  meta.json               parameters, start/stop times, counts

Encoding (JPEG by default) runs on writer threads with a bounded queue; when the
disk or CPU cannot keep up, frames are dropped and counted (never blocks the camera).
"""
import datetime
import json
import os
import queue
import threading
import time

import cv2
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger

from flight_recorder.core import (FRAME_FIELDS, ODOM_FIELDS, STATUS_FIELDS,
                                  CsvLog, RateGate, fmt, frame_filename,
                                  free_gb, image_to_bgr, make_session_dir)

try:
    from px4_msgs.msg import VehicleOdometry, VehicleStatus
    HAVE_PX4 = True
except ImportError:  # camera-only use without px4_msgs
    HAVE_PX4 = False

ARMED = 2
DISARMED = 1


class Session:
    """One recording: directory, CSV files, counters."""

    def __init__(self, root, tag, params):
        self.path = make_session_dir(root, tag)
        self.images = os.path.join(self.path, 'images')
        self.frames = CsvLog(os.path.join(self.path, 'frames.csv'), FRAME_FIELDS, 30)
        self.odom = CsvLog(os.path.join(self.path, 'odometry.csv'), ODOM_FIELDS, 200)
        self.status = CsvLog(os.path.join(self.path, 'vehicle_status.csv'), STATUS_FIELDS, 1)
        self.lock = threading.Lock()  # frames.csv is written from writer threads
        self.params = params
        self.t_start = datetime.datetime.now()
        self.mono_start = time.monotonic()
        self.next_idx = 0
        self.saved = 0
        self.dropped = 0       # queue full
        self.failed = 0        # encode/write error
        self.camera_info_saved = False
        self.stop_reason = ''

    def elapsed(self):
        return time.monotonic() - self.mono_start

    def close(self, reason):
        self.stop_reason = reason
        for c in (self.frames, self.odom, self.status):
            c.close()
        meta = {
            'start': self.t_start.isoformat(timespec='milliseconds'),
            'stop': datetime.datetime.now().isoformat(timespec='milliseconds'),
            'duration_s': round(self.elapsed(), 3),
            'stop_reason': reason,
            'frames_saved': self.saved,
            'frames_dropped_queue_full': self.dropped,
            'frames_failed': self.failed,
            'odometry_rows': self.odom.n,
            'status_rows': self.status.n,
            'params': self.params,
            'notes': {
                'stamp_ns': 'image header.stamp (ROS/system clock, sensor start-of-frame)',
                'recv_ns': 'system clock when the message reached the recorder',
                'odometry': 'PX4 vehicle_odometry, NED/FRD; q = body FRD -> reference (w,x,y,z)',
            },
        }
        with open(os.path.join(self.path, 'meta.json'), 'w') as f:
            json.dump(meta, f, indent=2)


class FlightRecorder(Node):
    def __init__(self):
        super().__init__('flight_recorder')
        self.declare_parameter('output_dir', '~/flight_logs')
        self.declare_parameter('session_tag', '')         # appended to the session dir name
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('save_fps', 0.0)            # 0 = every frame
        self.declare_parameter('format', 'jpg')            # jpg | png
        self.declare_parameter('jpeg_quality', 95)
        self.declare_parameter('writer_threads', 2)
        self.declare_parameter('queue_size', 60)           # frames (~2 s at 30 fps)
        self.declare_parameter('min_free_gb', 2.0)         # auto-stop below this
        self.declare_parameter('autostart', False)
        self.declare_parameter('record_on_arm', False)
        self.declare_parameter('px4', True)                # subscribe to PX4 topics
        self.declare_parameter('odometry_topic', '/fmu/out/vehicle_odometry')
        self.declare_parameter('status_topic', '/fmu/out/vehicle_status_v1')

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.fmt = p('format').lower().lstrip('.')
        if self.fmt not in ('jpg', 'png'):
            raise ValueError(f"format must be jpg|png, got '{self.fmt}'")
        self.enc_params = ([cv2.IMWRITE_JPEG_QUALITY, int(p('jpeg_quality'))]
                           if self.fmt == 'jpg' else [cv2.IMWRITE_PNG_COMPRESSION, 1])
        self.gate = RateGate(float(p('save_fps')))
        self.record_on_arm = bool(p('record_on_arm'))

        self.session = None
        self.session_by_arm = False
        self._slock = threading.Lock()  # guards self.session swaps
        self.odom = None                # (recv_ns, msg)
        self.arming = None
        self.nav_state = None
        self._last_image_ns = None
        self._win_saved = 0
        self._ticks = 0

        self.q = queue.Queue(maxsize=int(p('queue_size')))
        self._running = True
        self._writers = [threading.Thread(target=self._writer, daemon=True)
                         for _ in range(max(1, int(p('writer_threads'))))]
        for t in self._writers:
            t.start()

        img_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, p('image_topic'), self.on_image, img_qos)
        self.create_subscription(CameraInfo, p('camera_info_topic'), self.on_info, img_qos)

        if p('px4') and HAVE_PX4:
            px4_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                                 reliability=ReliabilityPolicy.BEST_EFFORT,
                                 durability=DurabilityPolicy.VOLATILE)
            self.create_subscription(VehicleOdometry, p('odometry_topic'), self.on_odom, px4_qos)
            self.create_subscription(VehicleStatus, p('status_topic'), self.on_status, px4_qos)
        elif p('px4'):
            self.get_logger().warn('px4_msgs not found: recording camera only')

        self.create_service(Trigger, '~/start', self.srv_start)
        self.create_service(Trigger, '~/stop', self.srv_stop)
        self.create_service(Trigger, '~/status', self.srv_status)
        self.status_pub = self.create_publisher(String, '~/state', 10)
        self.create_timer(1.0, self._tick)

        self.get_logger().info(
            f"ready: {p('image_topic')} -> {os.path.expanduser(p('output_dir'))} "
            f"({self.fmt}, save_fps={p('save_fps') or 'all'}, record_on_arm={self.record_on_arm})")
        if p('autostart'):
            self.start('autostart')

    # ---------------------------------------------------------------- control
    def _params_snapshot(self):
        names = ['output_dir', 'session_tag', 'image_topic', 'save_fps', 'format',
                 'jpeg_quality', 'writer_threads', 'queue_size', 'min_free_gb',
                 'record_on_arm', 'odometry_topic', 'status_topic']
        return {n: self.get_parameter(n).value for n in names}

    def start(self, why):
        with self._slock:
            if self.session is not None:
                return False, f'already recording: {self.session.path}'
            out = self.get_parameter('output_dir').value
            gb = free_gb(out)
            if gb < self.get_parameter('min_free_gb').value:
                return False, f'not enough disk space: {gb:.1f} GB free'
            s = Session(out, self.get_parameter('session_tag').value, self._params_snapshot())
            self.gate.reset()
            if self.arming is not None:  # state at start (on_status logs only changes)
                s.status.write({'recv_ns': self.get_clock().now().nanoseconds,
                                'timestamp_us': '', 'arming_state': self.arming,
                                'nav_state': self.nav_state})
            self.session = s
            self._win_saved = 0
            self._ticks = 0
        self.get_logger().info(f'REC START ({why}): {s.path}  [{gb:.0f} GB free]')
        return True, s.path

    def stop(self, why, drain_timeout_s=10.0):
        with self._slock:
            s = self.session
            if s is None:
                return False, 'not recording'
            self.session = None
            self.session_by_arm = False
        # let queued frames of this session finish
        t_end = time.monotonic() + drain_timeout_s
        while self.q.unfinished_tasks and time.monotonic() < t_end:
            time.sleep(0.02)
        with s.lock:
            s.close(why)
        msg = (f'{s.path}: {s.saved} frames in {s.elapsed():.1f} s, '
               f'dropped {s.dropped}, failed {s.failed}, odometry {s.odom.n} rows')
        self.get_logger().info(f'REC STOP ({why}): {msg}')
        return True, msg

    def srv_start(self, req, res):
        res.success, res.message = self.start('service')
        return res

    def srv_stop(self, req, res):
        res.success, res.message = self.stop('service')
        return res

    def srv_status(self, req, res):
        res.success = self.session is not None
        res.message = json.dumps(self._state())
        return res

    # ---------------------------------------------------------------- callbacks
    def on_image(self, msg):
        now_ns = self.get_clock().now().nanoseconds
        self._last_image_ns = now_ns
        s = self.session
        if s is None:
            return
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if not self.gate.keep(stamp_ns):
            return
        row = {'stamp_ns': stamp_ns, 'recv_ns': now_ns,
               'arming_state': self.arming if self.arming is not None else '',
               'nav_state': self.nav_state if self.nav_state is not None else ''}
        if self.odom is not None:
            o_ns, o = self.odom
            row['odom_age_ms'] = fmt((now_ns - o_ns) / 1e6, 1)
            row.update(zip(('x', 'y', 'z'), map(fmt, o.position)))
            row.update(zip(('qw', 'qx', 'qy', 'qz'), map(fmt, o.q)))
            row.update(zip(('vx', 'vy', 'vz'), map(fmt, o.velocity)))
        idx = s.next_idx
        s.next_idx += 1
        row['idx'] = idx
        row['file'] = 'images/' + frame_filename(idx, self.fmt)
        try:
            self.q.put_nowait((s, msg, row))
        except queue.Full:
            s.dropped += 1

    def on_info(self, msg):
        s = self.session
        if s is None or s.camera_info_saved:
            return
        info = {
            'image_width': msg.width, 'image_height': msg.height,
            'distortion_model': msg.distortion_model,
            'camera_matrix': {'rows': 3, 'cols': 3, 'data': list(msg.k)},
            'distortion_coefficients': {'rows': 1, 'cols': len(msg.d), 'data': list(msg.d)},
            'rectification_matrix': {'rows': 3, 'cols': 3, 'data': list(msg.r)},
            'projection_matrix': {'rows': 3, 'cols': 4, 'data': list(msg.p)},
        }
        with open(os.path.join(s.path, 'camera_info.yaml'), 'w') as f:
            yaml.safe_dump(info, f, sort_keys=False)
        s.camera_info_saved = True

    def on_odom(self, msg):
        now_ns = self.get_clock().now().nanoseconds
        self.odom = (now_ns, msg)
        s = self.session
        if s is None:
            return
        row = {'recv_ns': now_ns, 'timestamp_us': msg.timestamp,
               'timestamp_sample_us': msg.timestamp_sample, 'pose_frame': msg.pose_frame}
        row.update(zip(('x', 'y', 'z'), map(fmt, msg.position)))
        row.update(zip(('qw', 'qx', 'qy', 'qz'), map(fmt, msg.q)))
        row.update(zip(('vx', 'vy', 'vz'), map(fmt, msg.velocity)))
        row.update(zip(('wx', 'wy', 'wz'), map(fmt, msg.angular_velocity)))
        s.odom.write(row)

    def on_status(self, msg):
        changed = (msg.arming_state, msg.nav_state) != (self.arming, self.nav_state)
        prev_arming = self.arming
        self.arming, self.nav_state = msg.arming_state, msg.nav_state
        if changed:
            s = self.session
            if s is not None:
                s.status.write({'recv_ns': self.get_clock().now().nanoseconds,
                                'timestamp_us': msg.timestamp,
                                'arming_state': msg.arming_state, 'nav_state': msg.nav_state})
        if not self.record_on_arm or prev_arming == msg.arming_state:
            return
        if msg.arming_state == ARMED and self.session is None:
            ok, _ = self.start('armed')
            self.session_by_arm = ok
        elif msg.arming_state != ARMED and prev_arming == ARMED and self.session_by_arm:
            self.stop('disarmed')

    # ---------------------------------------------------------------- writer
    def _writer(self):
        while self._running or not self.q.empty():
            try:
                s, msg, row = self.q.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                img = image_to_bgr(msg.encoding, msg.height, msg.width, msg.step, msg.data)
                path = os.path.join(s.path, row['file'])
                if not cv2.imwrite(path, img, self.enc_params):
                    raise OSError(f'cv2.imwrite failed: {path}')
                with s.lock:
                    if not s.frames.f.closed:
                        s.frames.write(row)
                        s.saved += 1
            except Exception as e:  # noqa: BLE001
                s.failed += 1
                self.get_logger().error(f'frame {row["idx"]}: {e!r}',
                                        throttle_duration_sec=2.0)
            finally:
                self.q.task_done()

    # ---------------------------------------------------------------- periodic
    def _state(self):
        s = self.session
        now_ns = self.get_clock().now().nanoseconds
        st = {
            'recording': s is not None,
            'camera_ok': (self._last_image_ns is not None
                          and now_ns - self._last_image_ns < 1e9),
            'px4_ok': self.odom is not None and now_ns - self.odom[0] < 1e9,
            'armed': self.arming == ARMED if self.arming is not None else None,
            'nav_state': self.nav_state,
            'queue': self.q.qsize(),
        }
        if s is not None:
            st.update(path=s.path, elapsed_s=round(s.elapsed(), 1), saved=s.saved,
                      dropped=s.dropped, failed=s.failed)
        return st

    def _tick(self):
        st = self._state()
        self.status_pub.publish(String(data=json.dumps(st)))
        s = self.session
        if s is None:
            return
        if not st['camera_ok']:
            self.get_logger().warn('recording but no camera frames in the last second',
                                   throttle_duration_sec=5.0)
        gb = free_gb(s.path)
        if gb < self.get_parameter('min_free_gb').value:
            self.get_logger().error(f'disk almost full ({gb:.1f} GB): stopping')
            self.stop('disk_full')
            return
        self._ticks += 1
        if self._ticks % 5 == 0:
            fps = (s.saved - self._win_saved) / 5.0
            self._win_saved = s.saved
            self.get_logger().info(
                f'REC {s.elapsed():6.1f} s | saved {s.saved} ({fps:.1f} fps) | '
                f'dropped {s.dropped} | queue {self.q.qsize()} | '
                f'px4 {"ok" if st["px4_ok"] else "--"} | {gb:.0f} GB free')

    def destroy_node(self):
        if self.session is not None:
            self.stop('shutdown')
        self._running = False
        for t in self._writers:
            t.join(timeout=2.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = FlightRecorder()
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
