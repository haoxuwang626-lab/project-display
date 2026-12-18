#!/usr/bin/env python3
import math
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray


class BallStrikerDirectionalNode(Node):
    # ================= 状态定义 =================
    STATE_SEARCH = 0
    STATE_WAIT_STABLE = 1
    STATE_TURN_TO_PRE = 2
    STATE_GO_PRE = 3
    STATE_TURN_TO_STAGE = 4
    STATE_GO_STAGE = 5
    STATE_ALIGN_KICK = 6
    STATE_FINAL_VISUAL_ALIGN = 7
    STATE_RAM = 8
    STATE_BACKUP = 9
    STATE_WAIT_RESTART = 10

    def __init__(self):
        super().__init__('ball_striker_directional_node')

        # ================= 参数 =================
        # 搜索 / 转向
        self.declare_parameter('search_angular_speed', 0.55)
        self.declare_parameter('kp_yaw', 1.4)
        self.declare_parameter('max_angular_speed', 0.90)
        self.declare_parameter('min_turn_speed', 0.12)

        # 行走 / 撞击 / 后退
        self.declare_parameter('go_speed', 0.22)
        self.declare_parameter('go_speed_near', 0.14)
        self.declare_parameter('ram_speed', 0.95)
        self.declare_parameter('backup_speed', -0.28)

        self.declare_parameter('ram_duration', 0.42)
        self.declare_parameter('backup_duration', 0.45)

        # 目标丢失
        self.declare_parameter('lost_timeout', 0.8)
        self.declare_parameter('final_lost_timeout', 0.35)

        # 新增：视觉置信度门限
        self.declare_parameter('vision_conf_threshold', 0.50)

        # 容差
        self.declare_parameter('turn_yaw_tolerance', 0.10)
        self.declare_parameter('go_yaw_tolerance', 0.22)
        self.declare_parameter('align_yaw_tolerance', 0.07)
        self.declare_parameter('pos_tolerance', 0.07)

        # 稳定检测
        self.declare_parameter('stable_required_frames', 5)
        self.declare_parameter('stable_ball_move_threshold', 0.03)

        # 安全与路径规划
        self.declare_parameter('safe_ball_distance', 0.18)
        self.declare_parameter('safety_margin', 0.08)
        self.declare_parameter('pre_staging_radius', 0.50)
        self.declare_parameter('staging_offset', 0.45)

        # 相机外参
        self.declare_parameter('camera_forward_offset', 0.08)
        self.declare_parameter('camera_lateral_offset', 0.0)

        # 最终视觉闭环
        self.declare_parameter('final_align_yaw_tolerance', 0.07)
        self.declare_parameter('final_align_dist_min', 0.18)
        self.declare_parameter('final_align_dist_max', 0.30)
        self.declare_parameter('final_align_forward_speed', 0.10)
        self.declare_parameter('final_align_turn_gain', 1.25)
        self.declare_parameter('final_align_search_angular_speed', 0.25)

        # 撞击结束后的强制等待时间
        self.declare_parameter('restart_wait_duration', 4.0)

        # ================= 读取参数 =================
        self.search_angular_speed = float(self.get_parameter('search_angular_speed').value)

        self.kp_yaw = float(self.get_parameter('kp_yaw').value)
        self.max_angular_speed = float(self.get_parameter('max_angular_speed').value)
        self.min_turn_speed = float(self.get_parameter('min_turn_speed').value)

        self.go_speed = float(self.get_parameter('go_speed').value)
        self.go_speed_near = float(self.get_parameter('go_speed_near').value)
        self.ram_speed = float(self.get_parameter('ram_speed').value)
        self.backup_speed = float(self.get_parameter('backup_speed').value)

        self.ram_duration = float(self.get_parameter('ram_duration').value)
        self.backup_duration = float(self.get_parameter('backup_duration').value)

        self.lost_timeout = float(self.get_parameter('lost_timeout').value)
        self.final_lost_timeout = float(self.get_parameter('final_lost_timeout').value)

        self.vision_conf_threshold = float(
            self.get_parameter('vision_conf_threshold').value
        )

        self.turn_yaw_tolerance = float(self.get_parameter('turn_yaw_tolerance').value)
        self.go_yaw_tolerance = float(self.get_parameter('go_yaw_tolerance').value)
        self.align_yaw_tolerance = float(self.get_parameter('align_yaw_tolerance').value)
        self.pos_tolerance = float(self.get_parameter('pos_tolerance').value)

        self.stable_required_frames = int(self.get_parameter('stable_required_frames').value)
        self.stable_ball_move_threshold = float(
            self.get_parameter('stable_ball_move_threshold').value
        )

        self.safe_ball_distance = float(self.get_parameter('safe_ball_distance').value)
        self.safety_margin = float(self.get_parameter('safety_margin').value)
        self.pre_staging_radius = float(self.get_parameter('pre_staging_radius').value)
        self.staging_offset = float(self.get_parameter('staging_offset').value)

        self.camera_forward_offset = float(self.get_parameter('camera_forward_offset').value)
        self.camera_lateral_offset = float(self.get_parameter('camera_lateral_offset').value)

        self.final_align_yaw_tolerance = float(
            self.get_parameter('final_align_yaw_tolerance').value
        )
        self.final_align_dist_min = float(self.get_parameter('final_align_dist_min').value)
        self.final_align_dist_max = float(self.get_parameter('final_align_dist_max').value)
        self.final_align_forward_speed = float(
            self.get_parameter('final_align_forward_speed').value
        )
        self.final_align_turn_gain = float(
            self.get_parameter('final_align_turn_gain').value
        )
        self.final_align_search_angular_speed = float(
            self.get_parameter('final_align_search_angular_speed').value
        )

        self.restart_wait_duration = float(self.get_parameter('restart_wait_duration').value)

        self.staging_offset = max(
            self.staging_offset,
            self.safe_ball_distance + self.safety_margin
        )

        # ================= pub/sub =================
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.create_subscription(
            Float32MultiArray,
            '/ball_detector/ball_info',
            self.vision_cb,
            10
        )

        self.create_subscription(
            Odometry,
            '/odom',
            self.odom_cb,
            10
        )

        self.timer = self.create_timer(0.05, self.loop)  # 20Hz

        # ================= 状态 =================
        self.state = self.STATE_SEARCH
        self.state_start_time = time.time()

        # ================= 视觉 =================
        self.detected = False
        self.conf = 0.0
        self.distance = -1.0
        self.yaw = 0.0
        self.ball_cam_x = 0.0
        self.ball_cam_y = 0.0
        self.ball_cam_z = 0.0
        self.last_seen_time = 0.0
        self.final_lost_start_time = None

        # ================= odom =================
        self.odom_ready = False
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw_world = 0.0

        # ================= 稳定检测 =================
        self.stable_count = 0
        self.last_stable_ball_x = None
        self.last_stable_ball_y = None

        # ================= 锁定的规划结果 =================
        self.locked_ball_world_x = None
        self.locked_ball_world_y = None
        self.kick_yaw_world = None
        self.pre_staging_x = None
        self.pre_staging_y = None
        self.staging_x = None
        self.staging_y = None

        self.get_logger().info('Ball striker directional node started')
        self.get_logger().info(
            f'search_angular_speed={self.search_angular_speed:.2f}, '
            f'go_speed={self.go_speed:.2f}, '
            f'ram_speed={self.ram_speed:.2f}, '
            f'max_angular_speed={self.max_angular_speed:.2f}, '
            f'final_lost_timeout={self.final_lost_timeout:.2f}s, '
            f'vision_conf_threshold={self.vision_conf_threshold:.2f}'
        )

    # ================= 工具函数 =================
    def state_name(self):
        return [
            'SEARCH',
            'WAIT_STABLE',
            'TURN_TO_PRE',
            'GO_PRE',
            'TURN_TO_STAGE',
            'GO_STAGE',
            'ALIGN_KICK',
            'FINAL_VISUAL_ALIGN',
            'RAM',
            'BACKUP',
            'WAIT_RESTART'
        ][self.state]

    def set_state(self, new_state, msg=''):
        if self.state != new_state:
            self.state = new_state
            self.state_start_time = time.time()

            if new_state != self.STATE_FINAL_VISUAL_ALIGN:
                self.final_lost_start_time = None

            if msg:
                self.get_logger().info(msg)

    def clamp(self, value, low, high):
        return max(low, min(high, value))

    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def quaternion_to_yaw(self, x, y, z, w):
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    def distance_2d(self, x1, y1, x2, y2):
        return math.hypot(x2 - x1, y2 - y1)

    def stop_robot(self):
        self.cmd_pub.publish(Twist())

    def reset_stable_check(self):
        self.stable_count = 0
        self.last_stable_ball_x = None
        self.last_stable_ball_y = None

    def reset_plan(self):
        self.locked_ball_world_x = None
        self.locked_ball_world_y = None
        self.kick_yaw_world = None
        self.pre_staging_x = None
        self.pre_staging_y = None
        self.staging_x = None
        self.staging_y = None

    def full_reset_for_research(self):
        self.stop_robot()
        self.reset_stable_check()
        self.reset_plan()
        self.final_lost_start_time = None

    def is_ball_too_close(self):
        return self.detected and self.distance > 0.0 and self.distance < self.safe_ball_distance

    # ================= 回调 =================
    def odom_cb(self, msg: Odometry):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        self.robot_yaw_world = self.quaternion_to_yaw(q.x, q.y, q.z, q.w)
        self.odom_ready = True

    def vision_cb(self, msg: Float32MultiArray):
        if len(msg.data) < 14:
            return

        detected_2d = (msg.data[0] > 0.5)
        self.conf = float(msg.data[1])

        # 新增条件：只有 YOLO 置信度达到阈值，才算检测到足球
        self.detected = detected_2d and (self.conf >= self.vision_conf_threshold)

        self.distance = float(msg.data[2])   # 与当前 detector 保持兼容：这里是 z 深度
        self.yaw = float(msg.data[3])

        self.ball_cam_x = float(msg.data[7])
        self.ball_cam_y = float(msg.data[8])
        self.ball_cam_z = float(msg.data[9])

        if self.detected and self.distance > 0.0:
            self.last_seen_time = time.time()

    # ================= 坐标与规划 =================
    def get_ball_world_from_current_measurement(self):
        """
        detector 发布的是相机坐标系下的 (x, y, z)
        这里结合相机到车体的外参，再用 odom 转成世界坐标
        """
        if (not self.odom_ready) or (not self.detected) or (self.ball_cam_z <= 0.0):
            return None

        # 机器人局部平面：
        # 前向 = 相机z + 相机前向偏移
        # 左向 = -相机x + 横向偏移
        x_local_forward = self.ball_cam_z + self.camera_forward_offset
        y_local_left = -self.ball_cam_x + self.camera_lateral_offset

        ball_x = (
            self.robot_x
            + math.cos(self.robot_yaw_world) * x_local_forward
            - math.sin(self.robot_yaw_world) * y_local_left
        )
        ball_y = (
            self.robot_y
            + math.sin(self.robot_yaw_world) * x_local_forward
            + math.cos(self.robot_yaw_world) * y_local_left
        )
        return ball_x, ball_y

    def compute_right_kick_direction(self):
        """
        每次撞球时，让球朝机器人当前朝向的正右方运动
        """
        return self.normalize_angle(self.robot_yaw_world - math.pi / 2.0)

    def lock_plan_fixed_right(self):
        if (
            self.locked_ball_world_x is None or
            self.locked_ball_world_y is None or
            self.kick_yaw_world is None
        ):
            return False

        dir_x = math.cos(self.kick_yaw_world)
        dir_y = math.sin(self.kick_yaw_world)

        effective_offset = max(
            self.staging_offset,
            self.safe_ball_distance + self.safety_margin
        )
        self.staging_x = self.locked_ball_world_x - dir_x * effective_offset
        self.staging_y = self.locked_ball_world_y - dir_y * effective_offset

        # pre点：固定选目标方向的右侧
        right_x = dir_y
        right_y = -dir_x

        radius = max(
            self.pre_staging_radius,
            self.safe_ball_distance + self.safety_margin
        )
        self.pre_staging_x = self.locked_ball_world_x + right_x * radius
        self.pre_staging_y = self.locked_ball_world_y + right_y * radius

        return True

    def compute_target_yaw_to_point(self, tx, ty):
        return math.atan2(ty - self.robot_y, tx - self.robot_x)

    def signed_turn_speed(self, yaw_err, gain_scale=1.0):
        raw = gain_scale * self.kp_yaw * yaw_err
        raw = self.clamp(raw, -self.max_angular_speed, self.max_angular_speed)

        if abs(raw) < self.min_turn_speed:
            raw = math.copysign(self.min_turn_speed, yaw_err)

        return raw

    def control_turn_to_yaw(self, target_yaw, tolerance, cmd):
        yaw_err = self.normalize_angle(target_yaw - self.robot_yaw_world)

        if abs(yaw_err) <= tolerance:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            return True, yaw_err

        cmd.linear.x = 0.0
        cmd.angular.z = self.signed_turn_speed(yaw_err)
        return False, yaw_err

    def control_go_to_point(self, tx, ty, cmd):
        dx = tx - self.robot_x
        dy = ty - self.robot_y
        dist = math.hypot(dx, dy)

        if dist <= self.pos_tolerance:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            return True, 0.0, dist

        target_yaw = math.atan2(dy, dx)
        yaw_err = self.normalize_angle(target_yaw - self.robot_yaw_world)

        if abs(yaw_err) > self.go_yaw_tolerance:
            cmd.linear.x = 0.0
            cmd.angular.z = self.signed_turn_speed(yaw_err)
        else:
            linear_speed = self.go_speed if dist > 0.35 else self.go_speed_near
            cmd.linear.x = linear_speed
            cmd.angular.z = self.clamp(
                0.9 * self.kp_yaw * yaw_err,
                -0.7 * self.max_angular_speed,
                0.7 * self.max_angular_speed
            )

        return False, yaw_err, dist

    # ================= 主循环 =================
    def loop(self):
        cmd = Twist()
        now = time.time()
        dt_state = now - self.state_start_time

        self.get_logger().info(
            f'[STATE={self.state_name()}] detected={self.detected} '
            f'conf={self.conf:.2f} dist={self.distance:.2f} yaw={self.yaw:.2f} '
            f'cam_x={self.ball_cam_x:.2f} cam_z={self.ball_cam_z:.2f}',
            throttle_duration_sec=0.5
        )

        # ---------------- SEARCH ----------------
        if self.state == self.STATE_SEARCH:
            self.reset_stable_check()
            self.reset_plan()

            if not self.odom_ready:
                self.cmd_pub.publish(cmd)
                return

            if self.detected and self.ball_cam_z > 0.0:
                self.set_state(self.STATE_WAIT_STABLE, '发现球，进入稳定检测')
                return

            cmd.linear.x = 0.0
            cmd.angular.z = self.search_angular_speed

        # ---------------- WAIT_STABLE ----------------
        elif self.state == self.STATE_WAIT_STABLE:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

            if (not self.detected) or (self.ball_cam_z <= 0.0):
                if now - self.last_seen_time > self.lost_timeout:
                    self.reset_stable_check()
                    self.set_state(self.STATE_SEARCH, '稳定检测时丢球，回到搜索')
                    return
                self.cmd_pub.publish(cmd)
                return

            ball_world = self.get_ball_world_from_current_measurement()
            if ball_world is None:
                self.cmd_pub.publish(cmd)
                return

            cur_x, cur_y = ball_world

            if self.last_stable_ball_x is None:
                self.stable_count = 1
                self.last_stable_ball_x = cur_x
                self.last_stable_ball_y = cur_y
            else:
                move = self.distance_2d(
                    self.last_stable_ball_x, self.last_stable_ball_y,
                    cur_x, cur_y
                )

                if move <= self.stable_ball_move_threshold:
                    self.stable_count += 1
                else:
                    self.stable_count = 1

                self.last_stable_ball_x = cur_x
                self.last_stable_ball_y = cur_y

            self.get_logger().info(
                f'球稳定检测: {self.stable_count}/{self.stable_required_frames}, '
                f'ball_world=({cur_x:.2f}, {cur_y:.2f})',
                throttle_duration_sec=0.2
            )

            if self.stable_count >= self.stable_required_frames:
                self.locked_ball_world_x = cur_x
                self.locked_ball_world_y = cur_y
                self.kick_yaw_world = self.compute_right_kick_direction()

                if self.lock_plan_fixed_right():
                    self.get_logger().info(
                        f'规划已锁定: ball=({self.locked_ball_world_x:.2f},{self.locked_ball_world_y:.2f}), '
                        f'pre=({self.pre_staging_x:.2f},{self.pre_staging_y:.2f}), '
                        f'staging=({self.staging_x:.2f},{self.staging_y:.2f}), '
                        f'kick_yaw={self.kick_yaw_world:.2f}'
                    )
                    self.set_state(self.STATE_TURN_TO_PRE, '稳定满足，开始转向 pre 点')
                    return

                self.set_state(self.STATE_SEARCH, '规划失败，回到搜索')
                return

        # ---------------- TURN_TO_PRE ----------------
        elif self.state == self.STATE_TURN_TO_PRE:
            if not self.odom_ready or self.pre_staging_x is None or self.pre_staging_y is None:
                self.full_reset_for_research()
                self.set_state(self.STATE_SEARCH, 'TURN_TO_PRE 数据无效，回到搜索')
                return

            target_yaw = self.compute_target_yaw_to_point(self.pre_staging_x, self.pre_staging_y)
            done, yaw_err = self.control_turn_to_yaw(target_yaw, self.turn_yaw_tolerance, cmd)

            self.get_logger().info(
                f'TURN_TO_PRE yaw_err={yaw_err:.2f}',
                throttle_duration_sec=0.2
            )

            if done:
                self.set_state(self.STATE_GO_PRE, '转向 pre 点完成，开始前往 pre 点')
                return

        # ---------------- GO_PRE ----------------
        elif self.state == self.STATE_GO_PRE:
            if not self.odom_ready or self.pre_staging_x is None or self.pre_staging_y is None:
                self.full_reset_for_research()
                self.set_state(self.STATE_SEARCH, 'GO_PRE 数据无效，回到搜索')
                return

            if self.is_ball_too_close():
                self.set_state(self.STATE_BACKUP, '球距离过近，触发安全后退')
                return

            arrived, yaw_err, dist = self.control_go_to_point(self.pre_staging_x, self.pre_staging_y, cmd)

            self.get_logger().info(
                f'GO_PRE target=({self.pre_staging_x:.2f},{self.pre_staging_y:.2f}) '
                f'dist={dist:.2f} yaw_err={yaw_err:.2f}',
                throttle_duration_sec=0.2
            )

            if arrived:
                self.set_state(self.STATE_TURN_TO_STAGE, '到达 pre 点，开始转向 staging 点')
                return

        # ---------------- TURN_TO_STAGE ----------------
        elif self.state == self.STATE_TURN_TO_STAGE:
            if not self.odom_ready or self.staging_x is None or self.staging_y is None:
                self.full_reset_for_research()
                self.set_state(self.STATE_SEARCH, 'TURN_TO_STAGE 数据无效，回到搜索')
                return

            target_yaw = self.compute_target_yaw_to_point(self.staging_x, self.staging_y)
            done, yaw_err = self.control_turn_to_yaw(target_yaw, self.turn_yaw_tolerance, cmd)

            self.get_logger().info(
                f'TURN_TO_STAGE yaw_err={yaw_err:.2f}',
                throttle_duration_sec=0.2
            )

            if done:
                self.set_state(self.STATE_GO_STAGE, '转向 staging 点完成，开始前往 staging')
                return

        # ---------------- GO_STAGE ----------------
        elif self.state == self.STATE_GO_STAGE:
            if not self.odom_ready or self.staging_x is None or self.staging_y is None:
                self.full_reset_for_research()
                self.set_state(self.STATE_SEARCH, 'GO_STAGE 数据无效，回到搜索')
                return

            if self.is_ball_too_close():
                self.set_state(self.STATE_BACKUP, '球距离过近，触发安全后退')
                return

            arrived, yaw_err, dist = self.control_go_to_point(self.staging_x, self.staging_y, cmd)

            self.get_logger().info(
                f'GO_STAGE target=({self.staging_x:.2f},{self.staging_y:.2f}) '
                f'dist={dist:.2f} yaw_err={yaw_err:.2f}',
                throttle_duration_sec=0.2
            )

            if arrived:
                self.set_state(self.STATE_ALIGN_KICK, '到达 staging 点，开始对齐最终撞击方向')
                return

        # ---------------- ALIGN_KICK ----------------
        elif self.state == self.STATE_ALIGN_KICK:
            if not self.odom_ready or self.kick_yaw_world is None:
                self.full_reset_for_research()
                self.set_state(self.STATE_SEARCH, 'ALIGN_KICK 数据无效，回到搜索')
                return

            done, yaw_err = self.control_turn_to_yaw(
                self.kick_yaw_world,
                self.align_yaw_tolerance,
                cmd
            )

            self.get_logger().info(
                f'ALIGN_KICK yaw_err={yaw_err:.2f}',
                throttle_duration_sec=0.2
            )

            if done:
                self.final_lost_start_time = None
                self.set_state(self.STATE_FINAL_VISUAL_ALIGN, '方向对齐完成，进入最终视觉校正')
                return

        # ---------------- FINAL_VISUAL_ALIGN ----------------
        elif self.state == self.STATE_FINAL_VISUAL_ALIGN:
            if not self.detected or self.ball_cam_z <= 0.0:
                if self.final_lost_start_time is None:
                    self.final_lost_start_time = now

                lost_dt = now - self.final_lost_start_time

                self.get_logger().info(
                    f'FINAL_VISUAL_ALIGN: 丢球 {lost_dt:.2f}/{self.final_lost_timeout:.2f}s',
                    throttle_duration_sec=0.2
                )

                cmd.linear.x = 0.0
                cmd.angular.z = 0.0

                if lost_dt >= self.final_lost_timeout:
                    self.full_reset_for_research()
                    self.set_state(
                        self.STATE_SEARCH,
                        'FINAL_VISUAL_ALIGN 丢球超时，放弃旧规划，重新搜索'
                    )
                    return

                self.cmd_pub.publish(cmd)
                return

            self.final_lost_start_time = None

            if self.is_ball_too_close():
                self.set_state(self.STATE_BACKUP, '最终校正阶段球距离过近，触发后退')
                return

            yaw_err = self.yaw
            dist_now = self.ball_cam_z

            self.get_logger().info(
                f'FINAL_VISUAL_ALIGN yaw={yaw_err:.2f} dist={dist_now:.2f} cam_x={self.ball_cam_x:.2f}',
                throttle_duration_sec=0.2
            )

            if abs(yaw_err) <= self.final_align_yaw_tolerance and \
               self.final_align_dist_min <= dist_now <= self.final_align_dist_max:
                self.set_state(self.STATE_RAM, '最终视觉校正完成，开始撞击')
                return

            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

            if abs(yaw_err) > self.final_align_yaw_tolerance:
                turn_cmd = -self.final_align_turn_gain * yaw_err
                turn_cmd = self.clamp(turn_cmd, -0.45, 0.45)

                if abs(turn_cmd) < self.min_turn_speed:
                    turn_cmd = math.copysign(self.min_turn_speed, turn_cmd)

                cmd.angular.z = turn_cmd
            else:
                if dist_now > self.final_align_dist_max:
                    cmd.linear.x = self.final_align_forward_speed
                elif dist_now < self.final_align_dist_min:
                    cmd.linear.x = 0.0

        # ---------------- RAM ----------------
        elif self.state == self.STATE_RAM:
            if dt_state < self.ram_duration:
                cmd.linear.x = self.ram_speed
                cmd.angular.z = 0.0
                self.get_logger().info('撞击中...', throttle_duration_sec=0.2)
            else:
                self.set_state(self.STATE_BACKUP, '撞击完成，进入后退')
                return

        # ---------------- BACKUP ----------------
        elif self.state == self.STATE_BACKUP:
            if dt_state < self.backup_duration:
                cmd.linear.x = self.backup_speed
                cmd.angular.z = 0.0
                self.get_logger().info('后退中...', throttle_duration_sec=0.2)
            else:
                self.set_state(self.STATE_WAIT_RESTART, '后退完成，进入等待')
                return

        # ---------------- WAIT_RESTART ----------------
        elif self.state == self.STATE_WAIT_RESTART:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

            self.get_logger().info(
                f'WAIT_RESTART: 等待重新开始 {dt_state:.2f}/{self.restart_wait_duration:.2f}s',
                throttle_duration_sec=0.5
            )

            if dt_state >= self.restart_wait_duration:
                self.reset_stable_check()
                self.reset_plan()
                self.final_lost_start_time = None
                self.set_state(self.STATE_SEARCH, '等待结束，开始下一轮搜索')
                return

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = BallStrikerDirectionalNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()