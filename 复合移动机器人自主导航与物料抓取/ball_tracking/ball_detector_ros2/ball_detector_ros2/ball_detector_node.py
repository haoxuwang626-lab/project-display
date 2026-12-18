#!/usr/bin/env python3
import math
import time
import threading
from collections import deque

import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.executors import MultiThreadedExecutor

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge
from image_geometry import PinholeCameraModel
from ultralytics import YOLO

from message_filters import Subscriber, ApproximateTimeSynchronizer


class BallDetectorNode(Node):
    def __init__(self):
        super().__init__('ball_detector_node')

        # ================= 参数 =================
        self.declare_parameter('log_interval_sec', 1.0)

        self.declare_parameter('color_topic', '/camera/color/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        self.declare_parameter('depth_topic', '/camera/depth/image_raw')
        self.declare_parameter(
            'model_path',
            '/home/agilex/football_datatest/runs/detect/train4/weights/best.pt'
        )

        # 兼容复杂版：类别筛选
        self.declare_parameter(
            'ball_class_names',
            ['football', 'Soccer ball', 'soccer', 'ball']
        )

        self.declare_parameter('conf_threshold', 0.25)
        self.declare_parameter('sync_queue_size', 10)
        self.declare_parameter('sync_slop_sec', 0.50)
        self.declare_parameter('yolo_imgsz', 224)

        # 深度抗干扰
        self.declare_parameter('min_depth_m', 0.10)
        self.declare_parameter('max_depth_m', 5.0)
        self.declare_parameter('bbox_shrink_x', 0.25)
        self.declare_parameter('bbox_shrink_y', 0.25)
        self.declare_parameter('depth_inlier_thresh_m', 0.20)
        self.declare_parameter('min_valid_depth_pixels', 8)
        self.declare_parameter('depth_history_size', 5)

        # 位置滤波
        self.declare_parameter('enable_position_filter', True)
        self.declare_parameter('position_filter_alpha', 0.65)

        # 调试 / 超时 / 重发
        self.declare_parameter('preview_period_sec', 0.10)
        self.declare_parameter('result_timeout_sec', 30.0)
        self.declare_parameter('republish_period_sec', 0.10)

        # worker
        self.declare_parameter('worker_sleep_sec', 0.01)

        # 兼容“简短版语义”：当前帧没有结果时是否立刻发布空结果
        self.declare_parameter('publish_empty_immediately', True)

        # 是否持续重发最近一次有效结果（复杂版功能）
        self.declare_parameter('enable_republish_last_valid', True)

        # verbose
        self.declare_parameter('verbose_log', False)

        # ================= 读取参数 =================
        self.log_interval_sec = float(self.get_parameter('log_interval_sec').value)

        self.color_topic = self.get_parameter('color_topic').value
        self.camera_info_topic = self.get_parameter('camera_info_topic').value
        self.depth_topic = self.get_parameter('depth_topic').value
        self.model_path = self.get_parameter('model_path').value

        self.ball_class_names = [
            str(x).strip() for x in self.get_parameter('ball_class_names').value
        ]

        self.conf_threshold = float(self.get_parameter('conf_threshold').value)
        self.sync_queue_size = int(self.get_parameter('sync_queue_size').value)
        self.sync_slop_sec = float(self.get_parameter('sync_slop_sec').value)
        self.yolo_imgsz = int(self.get_parameter('yolo_imgsz').value)

        self.min_depth_m = float(self.get_parameter('min_depth_m').value)
        self.max_depth_m = float(self.get_parameter('max_depth_m').value)
        self.bbox_shrink_x = float(self.get_parameter('bbox_shrink_x').value)
        self.bbox_shrink_y = float(self.get_parameter('bbox_shrink_y').value)
        self.depth_inlier_thresh_m = float(self.get_parameter('depth_inlier_thresh_m').value)
        self.min_valid_depth_pixels = int(self.get_parameter('min_valid_depth_pixels').value)
        self.depth_history_size = int(self.get_parameter('depth_history_size').value)

        self.enable_position_filter = bool(self.get_parameter('enable_position_filter').value)
        self.position_filter_alpha = float(self.get_parameter('position_filter_alpha').value)

        self.preview_period_sec = float(self.get_parameter('preview_period_sec').value)
        self.result_timeout_sec = float(self.get_parameter('result_timeout_sec').value)
        self.republish_period_sec = float(self.get_parameter('republish_period_sec').value)

        self.worker_sleep_sec = float(self.get_parameter('worker_sleep_sec').value)

        self.publish_empty_immediately = bool(
            self.get_parameter('publish_empty_immediately').value
        )
        self.enable_republish_last_valid = bool(
            self.get_parameter('enable_republish_last_valid').value
        )

        self.verbose_log = bool(self.get_parameter('verbose_log').value)

        # ================= 工具 =================
        self.bridge = CvBridge()
        self.cam_model = PinholeCameraModel()
        self.camera_ready = False

        self.data_lock = threading.Lock()
        self.last_log_time = {}

        # 最新同步帧（保留简短版“只处理最新帧”的思想）
        self.latest_color = None
        self.latest_depth = None
        self.latest_pair_seq = 0
        self.last_processed_pair_seq = -1

        # 调试图
        self.last_debug_img = None
        self.last_debug_header = None

        # 最近一次有效结果缓存（复杂版功能）
        self.last_valid_header = None
        self.last_valid_point_xyz = None
        self.last_valid_info_data = None
        self.last_detection_time_sec = None

        # 深度与位置滤波缓存
        self.depth_history = deque(maxlen=self.depth_history_size)
        self.filtered_x = None
        self.filtered_y = None
        self.filtered_z = None

        # worker 线程控制
        self.stop_worker = False

        # ================= YOLO =================
        self.get_logger().info('===== BALL DETECTOR MERGED VERSION =====')
        self.get_logger().info(f'Loading YOLO model: {self.model_path}')
        self.model = YOLO(self.model_path)
        self.get_logger().info(f'Model class names: {self.model.names}')
        self.get_logger().info(f'Accepted ball classes: {self.ball_class_names}')

        # ================= QoS =================
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # ================= 发布 =================
        self.debug_pub = self.create_publisher(Image, '/ball_detector/debug_image', 10)
        self.point_pub = self.create_publisher(PointStamped, '/ball_detector/ball_point', 10)
        self.info_pub = self.create_publisher(Float32MultiArray, '/ball_detector/ball_info', 10)

        # ================= 相机 =================
        self.create_subscription(
            CameraInfo, self.camera_info_topic, self.camera_info_cb, sensor_qos
        )

        self.color_sub = Subscriber(self, Image, self.color_topic, qos_profile=sensor_qos)
        self.depth_sub = Subscriber(self, Image, self.depth_topic, qos_profile=sensor_qos)

        self.sync = ApproximateTimeSynchronizer(
            [self.color_sub, self.depth_sub],
            queue_size=self.sync_queue_size,
            slop=self.sync_slop_sec
        )
        self.sync.registerCallback(self.sync_cb)

        # ================= Timer =================
        self.preview_timer = self.create_timer(self.preview_period_sec, self.preview_timer_cb)
        self.timeout_timer = self.create_timer(0.1, self.check_timeout_cb)

        if self.enable_republish_last_valid:
            self.republish_timer = self.create_timer(
                self.republish_period_sec,
                self.republish_last_valid_cb
            )

        # ================= Worker =================
        self.worker_thread = threading.Thread(target=self.worker_loop, daemon=True)
        self.worker_thread.start()

        self.get_logger().info('ball_detector_node started')
        self.get_logger().info(
            f'params: '
            f'conf={self.conf_threshold:.2f}, '
            f'min_depth={self.min_depth_m:.2f}m, '
            f'max_depth={self.max_depth_m:.2f}m, '
            f'sync_queue={self.sync_queue_size}, '
            f'sync_slop={self.sync_slop_sec:.3f}s, '
            f'yolo_imgsz={self.yolo_imgsz}, '
            f'result_timeout={self.result_timeout_sec:.2f}s, '
            f'republish={self.enable_republish_last_valid}'
        )

    # ================= 日志节流 =================
    def log_throttle(self, key, interval, text, level='info'):
        now = self.get_clock().now().nanoseconds / 1e9
        last = self.last_log_time.get(key, 0.0)
        if (now - last) > interval:
            if level == 'warn':
                self.get_logger().warn(text)
            elif level == 'error':
                self.get_logger().error(text)
            else:
                self.get_logger().info(text)
            self.last_log_time[key] = now

    # ================= 回调 =================
    def camera_info_cb(self, msg):
        if not self.camera_ready:
            self.cam_model.fromCameraInfo(msg)
            self.camera_ready = True
            self.get_logger().info('Camera ready')

    def sync_cb(self, color_msg, depth_msg):
        color_t = self._stamp_to_sec(color_msg.header.stamp)
        depth_t = self._stamp_to_sec(depth_msg.header.stamp)
        age = abs(depth_t - color_t)

        with self.data_lock:
            self.latest_color = color_msg
            self.latest_depth = depth_msg
            self.latest_pair_seq += 1
            pair_seq = self.latest_pair_seq

        if self.verbose_log:
            self.log_throttle(
                'sync',
                self.log_interval_sec,
                f'[sync] color={color_t:.3f} depth={depth_t:.3f} age={age:.3f}s seq={pair_seq}'
            )

    # ================= Worker =================
    def worker_loop(self):
        while rclpy.ok() and not self.stop_worker:
            if not self.camera_ready:
                time.sleep(0.05)
                continue

            with self.data_lock:
                color_msg = self.latest_color
                depth_msg = self.latest_depth
                pair_seq = self.latest_pair_seq

            if color_msg is None or depth_msg is None:
                time.sleep(self.worker_sleep_sec)
                continue

            # 只处理最新同步帧（保留简短版核心行为）
            if pair_seq == self.last_processed_pair_seq:
                time.sleep(self.worker_sleep_sec)
                continue

            try:
                color = self.bridge.imgmsg_to_cv2(color_msg, 'bgr8')
                depth = self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough')
            except Exception as e:
                self.get_logger().error(f'worker convert error: {e}')
                self.last_processed_pair_seq = pair_seq
                time.sleep(self.worker_sleep_sec)
                continue

            color_t = self._stamp_to_sec(color_msg.header.stamp)
            depth_t = self._stamp_to_sec(depth_msg.header.stamp)
            sync_age = abs(depth_t - color_t)

            try:
                self.process_frame_pair(color_msg, color, depth_msg, depth, pair_seq, sync_age)
            except Exception as e:
                self.get_logger().error(f'worker process error: {e}')

            self.last_processed_pair_seq = pair_seq
            time.sleep(self.worker_sleep_sec)

    # ================= 主处理 =================
    def process_frame_pair(self, color_msg, color, depth_msg, depth, pair_seq, sync_age):
        debug_img = color.copy()

        t0 = time.time()
        results = self.model.predict(
            source=color,
            imgsz=self.yolo_imgsz,
            conf=self.conf_threshold,
            verbose=False
        )
        infer_dt = time.time() - t0
        self.log_throttle('perf', 2.0, f'[perf] yolo inference = {infer_dt:.3f}s')

        # -------- 当前帧没有检测到：立刻发布空结果（保留简短版行为）--------
        if not results or results[0].boxes is None or len(results[0].boxes) == 0:
            cv2.putText(
                debug_img, 'no ball', (20, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2
            )
            self.update_last_debug(debug_img, color_msg.header)

            if self.publish_empty_immediately:
                self.publish_empty_info(color_msg.header)

            self.log_throttle('status_no_ball', self.log_interval_sec, '[status] no detection')
            return

        # -------- 复杂版：按类别筛选 + 面积加权选最优框 --------
        names = self.model.names
        boxes = results[0].boxes

        if self.verbose_log:
            det_lines = []
            for i in range(len(boxes)):
                cls_id = int(boxes.cls[i].item())
                conf = float(boxes.conf[i].item())
                cls_name = names[cls_id]
                det_lines.append(f'{cls_name}:{conf:.2f}')
            if det_lines:
                self.log_throttle('det_list', self.log_interval_sec, '[det] ' + ', '.join(det_lines))

        best_det = None
        best_score = -1.0

        for i in range(len(boxes)):
            cls_id = int(boxes.cls[i].item())
            conf = float(boxes.conf[i].item())
            cls_name = names[cls_id]

            if cls_name not in self.ball_class_names:
                continue
            if conf < self.conf_threshold:
                continue

            xyxy = boxes.xyxy[i].cpu().numpy().astype(int)
            x1, y1, x2, y2 = xyxy
            area = max(0, x2 - x1) * max(0, y2 - y1)

            # 比原简短版更稳：不是直接拿第一个框，而是选 score 最优
            score = conf * area
            if score > best_score:
                best_score = score
                best_det = (xyxy, conf, cls_name)

        # 如果类别过滤后没有球
        if best_det is None:
            cv2.putText(
                debug_img, 'target class filtered out', (20, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2
            )
            self.update_last_debug(debug_img, color_msg.header)

            if self.publish_empty_immediately:
                self.publish_empty_info(color_msg.header)

            self.log_throttle(
                'status_filtered',
                self.log_interval_sec,
                '[status] no valid target after class filtering'
            )
            return

        (x1, y1, x2, y2), conf, cls_name = best_det

        h, w = color.shape[:2]
        x1 = int(np.clip(x1, 0, w - 1))
        x2 = int(np.clip(x2, 0, w - 1))
        y1 = int(np.clip(y1, 0, h - 1))
        y2 = int(np.clip(y2, 0, h - 1))

        if x2 <= x1 or y2 <= y1:
            cv2.putText(
                debug_img, 'invalid bbox', (20, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2
            )
            self.update_last_debug(debug_img, color_msg.header)

            if self.publish_empty_immediately:
                self.publish_empty_info(color_msg.header)
            return

        bbox_w = float(x2 - x1)
        bbox_h = float(y2 - y1)
        bbox_area = float((x2 - x1) * (y2 - y1))

        # 原始 bbox 中心（用于显示）
        u = int((x1 + x2) / 2)
        v = int((y1 + y2) / 2)

        # -------- 复杂版：从 bbox 内缩 ROI 里做稳健深度估计 --------
        depth_m, u_depth, v_depth, roi_rect = self.get_depth_from_bbox(
            depth, x1, y1, x2, y2, self.min_depth_m, self.max_depth_m
        )

        # 当前帧深度无效：立刻发布空结果（保留简短版行为）
        if depth_m is None:
            self.draw_box(
                debug_img, x1, y1, x2, y2, u, v,
                f'{cls_name} {conf:.2f} depth invalid'
            )

            if roi_rect is not None:
                rx1, ry1, rx2, ry2 = roi_rect
                cv2.rectangle(debug_img, (rx1, ry1), (rx2, ry2), (0, 255, 255), 2)

            self.update_last_debug(debug_img, color_msg.header)

            if self.publish_empty_immediately:
                self.publish_empty_info(color_msg.header)

            self.log_throttle(
                'status_depth_invalid',
                self.log_interval_sec,
                '[status] depth invalid in current frame'
            )
            return

        # 深度历史滤波
        depth_m = self.filter_depth(depth_m)
        if depth_m is None:
            self.draw_box(
                debug_img, x1, y1, x2, y2, u, v,
                f'{cls_name} {conf:.2f} depth filter invalid'
            )
            self.update_last_debug(debug_img, color_msg.header)

            if self.publish_empty_immediately:
                self.publish_empty_info(color_msg.header)
            return

        # -------- 反投影到相机坐标系 --------
        fx = self.cam_model.fx()
        fy = self.cam_model.fy()
        cx = self.cam_model.cx()
        cy = self.cam_model.cy()

        x = (u_depth - cx) * depth_m / fx
        y = (v_depth - cy) * depth_m / fy
        z = depth_m

        # 位置滤波
        if self.enable_position_filter:
            x, y, z = self.filter_position(x, y, z)

        yaw = math.atan2(x, z)
        pitch = math.atan2(y, z)
        euclidean_distance = math.sqrt(x * x + y * y + z * z)

        # 重要：为了兼容你原来的控制节点，data[2] 仍然发布 z 深度，不改成欧氏距离
        # 因为你的 striker 中明确把它当“detector里这里其实是 z 深度”在使用
        info_data = [
            1.0,              # detected_2d
            float(conf),      # conf
            float(z),         # distance (兼容旧控制逻辑：这里仍放 z 深度)
            float(yaw),       # yaw
            float(pitch),     # pitch
            float(u_depth), float(v_depth),
            float(x), float(y), float(z),
            float(bbox_w), float(bbox_h), float(bbox_area),
            1.0               # detected_3d
        ]

        label = (
            f'{cls_name} {conf:.2f} '
            f'z={z:.2f}m d={euclidean_distance:.2f}m yaw={yaw:.2f}'
        )
        self.draw_box(debug_img, x1, y1, x2, y2, u, v, label)

        if roi_rect is not None:
            rx1, ry1, rx2, ry2 = roi_rect
            cv2.rectangle(debug_img, (rx1, ry1), (rx2, ry2), (255, 255, 0), 2)

        cv2.circle(debug_img, (u_depth, v_depth), 4, (255, 0, 0), -1)

        self.update_last_debug(debug_img, color_msg.header)

        # 立即发布当前帧结果
        self.publish_ball_point(color_msg.header, x, y, z)
        self.publish_ball_info_from_list(info_data)

        # 缓存最近一次有效结果，供复杂版“持续重发”功能使用
        self.last_valid_header = color_msg.header
        self.last_valid_point_xyz = (x, y, z)
        self.last_valid_info_data = info_data
        self.last_detection_time_sec = self.get_clock().now().nanoseconds / 1e9

        self.get_logger().info(
            f'[status] success z={z:.2f}m d={euclidean_distance:.2f}m yaw={yaw:.2f}'
        )

    # ================= 预览图 =================
    def preview_timer_cb(self):
        img_to_pub = None
        header = None

        with self.data_lock:
            if self.last_debug_img is not None and self.last_debug_header is not None:
                img_to_pub = self.last_debug_img.copy()
                header = self.last_debug_header
            elif self.latest_color is not None:
                try:
                    img_to_pub = self.bridge.imgmsg_to_cv2(self.latest_color, 'bgr8')
                    header = self.latest_color.header
                except Exception:
                    img_to_pub = None
                    header = None

        if img_to_pub is None or header is None:
            return

        if self.last_debug_img is None:
            cv2.putText(
                img_to_pub,
                'waiting for synced color+depth...',
                (20, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 255, 255),
                2
            )

        self.publish_debug_image(img_to_pub, header)

    # ================= 周期重发最近一次有效结果 =================
    def republish_last_valid_cb(self):
        if not self.enable_republish_last_valid:
            return

        if self.last_detection_time_sec is None:
            return

        now_sec = self.get_clock().now().nanoseconds / 1e9
        if (now_sec - self.last_detection_time_sec) > self.result_timeout_sec:
            return

        if self.last_valid_header is None or \
           self.last_valid_point_xyz is None or \
           self.last_valid_info_data is None:
            return

        x, y, z = self.last_valid_point_xyz
        self.publish_ball_point(self.last_valid_header, x, y, z)
        self.publish_ball_info_from_list(self.last_valid_info_data)

    # ================= 超时清空 =================
    def check_timeout_cb(self):
        if self.last_detection_time_sec is None:
            return

        now_sec = self.get_clock().now().nanoseconds / 1e9
        if (now_sec - self.last_detection_time_sec) <= self.result_timeout_sec:
            return

        self.publish_empty_info()
        self.last_detection_time_sec = None

        self.filtered_x = None
        self.filtered_y = None
        self.filtered_z = None
        self.depth_history.clear()

        self.last_valid_header = None
        self.last_valid_point_xyz = None
        self.last_valid_info_data = None

        with self.data_lock:
            if self.latest_color is not None:
                try:
                    img = self.bridge.imgmsg_to_cv2(self.latest_color, 'bgr8')
                    cv2.putText(
                        img,
                        'timeout: waiting for new synced pair',
                        (20, 30),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.8,
                        (0, 0, 255),
                        2
                    )
                    self.last_debug_img = img
                    self.last_debug_header = self.latest_color.header
                except Exception:
                    pass

        self.log_throttle('timeout', self.log_interval_sec, '[timeout] detection expired -> publish empty')

    # ================= 滤波与深度工具 =================
    def filter_position(self, x, y, z):
        alpha = float(np.clip(self.position_filter_alpha, 0.0, 1.0))

        if self.filtered_x is None:
            self.filtered_x, self.filtered_y, self.filtered_z = x, y, z
        else:
            self.filtered_x = alpha * x + (1.0 - alpha) * self.filtered_x
            self.filtered_y = alpha * y + (1.0 - alpha) * self.filtered_y
            self.filtered_z = alpha * z + (1.0 - alpha) * self.filtered_z

        return self.filtered_x, self.filtered_y, self.filtered_z

    def filter_depth(self, depth_m):
        if depth_m is None:
            return None

        self.depth_history.append(depth_m)
        return float(np.median(np.array(self.depth_history, dtype=np.float32)))

    def get_depth_from_bbox(self, depth_img, x1, y1, x2, y2, min_depth_m=0.3, max_depth_m=3.0):
        """
        在 bbox 内部缩一个 ROI，取所有有效深度值的中值；
        再做一次以中值为中心的 inlier 筛选，提高抗干扰能力。
        """
        h, w = depth_img.shape[:2]

        x1 = int(np.clip(x1, 0, w - 1))
        x2 = int(np.clip(x2, 0, w - 1))
        y1 = int(np.clip(y1, 0, h - 1))
        y2 = int(np.clip(y2, 0, h - 1))

        if x2 <= x1 or y2 <= y1:
            return None, None, None, None

        bw = x2 - x1
        bh = y2 - y1

        shrink_x = float(np.clip(self.bbox_shrink_x, 0.0, 0.45))
        shrink_y = float(np.clip(self.bbox_shrink_y, 0.0, 0.45))

        rx1 = int(x1 + bw * shrink_x)
        rx2 = int(x2 - bw * shrink_x)
        ry1 = int(y1 + bh * shrink_y)
        ry2 = int(y2 - bh * shrink_y)

        if rx2 <= rx1 or ry2 <= ry1:
            return None, None, None, None

        roi = depth_img[ry1:ry2, rx1:rx2].astype(np.float32)

        if depth_img.dtype == np.uint16:
            roi /= 1000.0

        valid = roi[np.isfinite(roi)]
        valid = valid[(valid > min_depth_m) & (valid < max_depth_m)]

        if valid.size < self.min_valid_depth_pixels:
            return None, None, None, (rx1, ry1, rx2, ry2)

        med = float(np.median(valid))

        inliers = valid[np.abs(valid - med) < self.depth_inlier_thresh_m]
        if inliers.size >= max(5, self.min_valid_depth_pixels // 2):
            med = float(np.median(inliers))

        u_roi = int((rx1 + rx2) / 2)
        v_roi = int((ry1 + ry2) / 2)

        return med, u_roi, v_roi, (rx1, ry1, rx2, ry2)

    # ================= 发布 =================
    def publish_empty_info(self, header=None):
        info_msg = Float32MultiArray()
        info_msg.data = [
            0.0,   # detected_2d
            0.0,   # conf
            -1.0,  # distance / 兼容旧逻辑
            0.0,   # yaw
            0.0,   # pitch
            -1.0, -1.0,       # u, v
            0.0, 0.0, 0.0,    # x y z
            0.0, 0.0, 0.0,    # bbox_w, bbox_h, bbox_area
            0.0               # detected_3d
        ]
        self.info_pub.publish(info_msg)

        if header is not None:
            point_msg = PointStamped()
            point_msg.header = header
            point_msg.point.x = 0.0
            point_msg.point.y = 0.0
            point_msg.point.z = 0.0
            self.point_pub.publish(point_msg)

    def publish_ball_point(self, header, x, y, z):
        point_msg = PointStamped()
        point_msg.header = header
        point_msg.point.x = float(x)
        point_msg.point.y = float(y)
        point_msg.point.z = float(z)
        self.point_pub.publish(point_msg)

    def publish_ball_info_from_list(self, data_list):
        info_msg = Float32MultiArray()
        info_msg.data = [float(x) for x in data_list]
        self.info_pub.publish(info_msg)

    def publish_debug_image(self, img, header):
        try:
            dbg_msg = self.bridge.cv2_to_imgmsg(img, 'bgr8')
            dbg_msg.header = header
            self.debug_pub.publish(dbg_msg)
        except Exception as e:
            self.get_logger().error(f'publish_debug_image error: {e}')

    # ================= 画图 =================
    def draw_box(self, img, x1, y1, x2, y2, u, v, label):
        cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.circle(img, (u, v), 4, (0, 0, 255), -1)
        cv2.putText(
            img,
            label,
            (x1, max(20, y1 - 10)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 0),
            2
        )

    def update_last_debug(self, img, header):
        with self.data_lock:
            self.last_debug_img = img.copy()
            self.last_debug_header = header

    # ================= 工具 =================
    def _stamp_to_sec(self, stamp):
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def destroy_node(self):
        self.stop_worker = True
        try:
            if self.worker_thread.is_alive():
                self.worker_thread.join(timeout=1.0)
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BallDetectorNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()