import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64
import math
import time

class TurnControlLogger(Node):
    def __init__(self):
        super().__init__('turn_control_logger')
        
        # 参数配置
        self.declare_parameter('use_compensation', True)
        self.declare_parameter('min_turn_speed', 0.3)
        self.declare_parameter('kp', 1.2)
        self.declare_parameter('tolerance', 0.01)

        self.error_sub = self.create_subscription(Float64, '/vision/yaw_error', self.error_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # 用于记录时间
        self.start_time = None
        
        # 打印表头，方便复制到 Excel
        print("\n--- 实验数据开始 ---")
        print("Time_Seconds, Yaw_Error_Rad")

    def error_callback(self, msg):
        # 初始化开始时间
        if self.start_time is None:
            self.start_time = self.get_clock().now()

        # 计算相对时间（从收到第一个数据开始计秒）
        elapsed_time = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        error = msg.data
        
        # 获取逻辑参数
        use_comp = self.get_parameter('use_compensation').value
        min_speed = self.get_parameter('min_turn_speed').value
        kp = self.get_parameter('kp').value
        tol = self.get_parameter('tolerance').value

        # 计算控制输出
        output = kp * error
        if abs(error) > tol:
            if use_comp and abs(output) < min_speed:
                output = math.copysign(min_speed, error)
        else:
            output = 0.0

        # 执行控制
        twist = Twist()
        twist.angular.z = output
        self.cmd_pub.publish(twist)

        # --- 核心：直接打印到终端，你只需要复制这段 ---
        print(f"{elapsed_time:.3f}, {error:.4f}")

def main(args=None):
    rclpy.init(args=args)
    node = TurnControlLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("--- 实验结束 ---")
    node.destroy_node()
    rclpy.shutdown()