#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray


class BallStrikerNode(Node):
    # ---------------- 状态定义 ----------------
    STATE_SEARCH = 0
    STATE_APPROACH = 1
    STATE_RAM = 2
    STATE_BACKUP = 3

    def __init__(self):
        super().__init__('ball_striker_node')

        # ---------------- 参数 ----------------
        self.declare_parameter('search_angular_speed', 0.4)   # 搜索时原地旋转速度

        self.declare_parameter('kp_yaw', 1.5)                 # yaw比例控制
        self.declare_parameter('max_angular_speed', 1.2)      # 最大角速度

        self.declare_parameter('approach_speed_fast', 0.25)   # 对准后正常靠近速度
        self.declare_parameter('approach_speed_slow', 0.12)   # 轻微偏差时慢速靠近
        self.declare_parameter('ram_speed', 0.80)             # 撞击速度
        self.declare_parameter('backup_speed', -0.20)         # 后退速度

        self.declare_parameter('ram_distance', 0.35)          # 触发撞击距离阈值（米）
        self.declare_parameter('ram_duration', 0.5)           # 撞击持续时间（秒）
        self.declare_parameter('backup_duration', 0.5)        # 后退持续时间（秒）

        self.declare_parameter('lost_timeout', 0.8)           # 丢球多久后回到搜索

        # 对齐阈值
        self.declare_parameter('yaw_turn_only_threshold', 0.15)   # 偏差大于它时只转不走
        self.declare_parameter('yaw_slow_move_threshold', 0.12)   # 小于它时认为对得比较正

        # 连续满足多少帧才允许撞击
        self.declare_parameter('ram_ready_required_frames', 2)

        # ---------------- 读取参数 ----------------
        self.search_angular_speed = float(self.get_parameter('search_angular_speed').value)

        self.kp_yaw = float(self.get_parameter('kp_yaw').value)
        self.max_angular_speed = float(self.get_parameter('max_angular_speed').value)

        self.approach_speed_fast = float(self.get_parameter('approach_speed_fast').value)
        self.approach_speed_slow = float(self.get_parameter('approach_speed_slow').value)
        self.ram_speed = float(self.get_parameter('ram_speed').value)
        self.backup_speed = float(self.get_parameter('backup_speed').value)

        self.ram_distance = float(self.get_parameter('ram_distance').value)
        self.ram_duration = float(self.get_parameter('ram_duration').value)
        self.backup_duration = float(self.get_parameter('backup_duration').value)

        self.lost_timeout = float(self.get_parameter('lost_timeout').value)

        self.yaw_turn_only_threshold = float(self.get_parameter('yaw_turn_only_threshold').value)
        self.yaw_slow_move_threshold = float(self.get_parameter('yaw_slow_move_threshold').value)

        self.ram_ready_required_frames = int(self.get_parameter('ram_ready_required_frames').value)

        # ---------------- 发布/订阅 ----------------
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.create_subscription(
            Float32MultiArray,
            '/ball_detector/ball_info',
            self.vision_cb,
            10
        )

        # 控制循环 20Hz
        self.timer = self.create_timer(0.05, self.loop)

        # ---------------- 状态变量 ----------------
        self.state = self.STATE_SEARCH
        self.state_start_time = time.time()

        # ---------------- 视觉变量 ----------------
        self.detected = False
        self.distance = -1.0
        self.yaw = 0.0
        self.last_seen_time = 0.0

        # ---------------- 撞击准备计数 ----------------
        self.ram_ready_count = 0

        self.get_logger().info('Ball striker node started (stable ram version)')

    # ---------------- 工具函数 ----------------
    def state_name(self):
        return ['SEARCH', 'APPROACH', 'RAM', 'BACKUP'][self.state]

    def set_state(self, new_state, msg=''):
        if self.state != new_state:
            self.state = new_state
            self.state_start_time = time.time()
            if msg:
                self.get_logger().info(msg)

    def clamp(self, value, low, high):
        return max(low, min(high, value))

    # ---------------- 视觉回调 ----------------
    def vision_cb(self, msg: Float32MultiArray):
        if len(msg.data) < 4:
            return

        self.detected = (msg.data[0] > 0.5)
        self.distance = float(msg.data[2])
        self.yaw = float(msg.data[3])

        if self.detected and self.distance > 0.0:
            self.last_seen_time = time.time()

    # ---------------- 主循环 ----------------
    def loop(self):
        cmd = Twist()
        now = time.time()
        dt_state = now - self.state_start_time

        # 节流日志
        self.get_logger().info(
            f'[STATE={self.state_name()}] detected={self.detected} '
            f'distance={self.distance:.2f} yaw={self.yaw:.2f} '
            f'ram_ready_count={self.ram_ready_count}',
            throttle_duration_sec=0.5
        )

        # ================ 1. 搜索 ================
        if self.state == self.STATE_SEARCH:
            self.ram_ready_count = 0

            if self.detected and self.distance > 0.0:
                self.set_state(self.STATE_APPROACH, '发现球，进入靠近阶段')
                return

            cmd.linear.x = 0.0
            cmd.angular.z = self.search_angular_speed

        # ================ 2. 靠近 ================
        elif self.state == self.STATE_APPROACH:
            # 丢球处理
            if (not self.detected) or (self.distance <= 0.0):
                self.ram_ready_count = 0
                if now - self.last_seen_time > self.lost_timeout:
                    self.set_state(self.STATE_SEARCH, '目标丢失，回到搜索阶段')
                    return
                else:
                    # 短暂丢失时停住，避免误冲
                    cmd.linear.x = 0.0
                    cmd.angular.z = 0.0
                    self.cmd_pub.publish(cmd)
                    return

            # ---------------- 撞击触发条件：近 + 对正 + 连续多帧 ----------------
            if self.distance <= self.ram_distance and abs(self.yaw) <= self.yaw_slow_move_threshold:
                self.ram_ready_count += 1
            else:
                self.ram_ready_count = 0

            if self.ram_ready_count >= self.ram_ready_required_frames:
                self.set_state(
                    self.STATE_RAM,
                    f'进入撞击阶段：distance={self.distance:.2f}m yaw={self.yaw:.2f}'
                )
                return

            # ---------------- 靠近控制 ----------------
            angular_z = -self.kp_yaw * self.yaw
            angular_z = self.clamp(angular_z, -self.max_angular_speed, self.max_angular_speed)
            cmd.angular.z = angular_z

            abs_yaw = abs(self.yaw)

            if abs_yaw > self.yaw_turn_only_threshold:
                # 偏差太大，只转不前进
                cmd.linear.x = 0.0
            elif abs_yaw > self.yaw_slow_move_threshold:
                # 轻微偏差，慢速靠近
                cmd.linear.x = self.approach_speed_slow
            else:
                # 对得比较正，正常靠近
                cmd.linear.x = self.approach_speed_fast

        # ================ 3. 撞击 ================
        elif self.state == self.STATE_RAM:
            if dt_state < self.ram_duration:
                # 一旦进入撞击，不再根据视觉修方向，直接直冲
                cmd.linear.x = self.ram_speed
                cmd.angular.z = 0.0
                self.get_logger().info(
                    '撞击中...',
                    throttle_duration_sec=0.2
                )
            else:
                self.ram_ready_count = 0
                self.set_state(self.STATE_BACKUP, '撞击完成，进入后退阶段')
                return

        # ================ 4. 后退 ================
        elif self.state == self.STATE_BACKUP:
            if dt_state < self.backup_duration:
                cmd.linear.x = self.backup_speed
                cmd.angular.z = 0.0
                self.get_logger().info(
                    '后退中...',
                    throttle_duration_sec=0.2
                )
            else:
                self.ram_ready_count = 0
                self.set_state(self.STATE_SEARCH, '后退完成，开始下一轮搜索')
                return

        # 发布速度
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = BallStrikerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop_cmd = Twist()
        node.cmd_pub.publish(stop_cmd)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()