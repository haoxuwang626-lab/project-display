import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64
import math
import time

class TurnControlExperiment(Node):
    def __init__(self):
        super().__init__('turn_control_test')
        
        # --- 实验参数 ---
        self.declare_parameter('use_compensation', False) 
        self.declare_parameter('min_turn_speed', 0.35)    
        self.declare_parameter('kp', 1.4)
        self.declare_parameter('tolerance', 0.02)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.error_pub = self.create_publisher(Float64, '/yaw_error', 10)

        # 实验状态记录
        self.current_yaw = 0.5  # 初始偏航角 30度
        self.start_time = time.time()
        self.data_history = []  # 存储 (时间, 误差)
        self.is_finished = False

        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info(f"\n>>> 实验开始！模式: {'开启补偿' if self.get_parameter('use_compensation').value else '关闭补偿'}\n")

    def control_loop(self):
        if self.is_finished:
            return

        # 1. 获取参数
        use_comp = self.get_parameter('use_compensation').value
        kp = self.get_parameter('kp').value
        min_speed = self.get_parameter('min_turn_speed').value
        tol = self.get_parameter('tolerance').value
        
        # 2. 计算误差与控制量
        error = 0.0 - self.current_yaw
        raw_output = kp * error
        final_output = raw_output

        # 3. 记录数据
        elapsed_time = time.time() - self.start_time
        self.data_history.append((round(elapsed_time, 2), round(error, 4)))

        # 4. 补偿逻辑与停止判断
        # 模拟物理特性：如果没有补偿且输出太小，小车就不动了
        deadzone_limit = 0.25 # 假设低于0.25的输出带不动电机
        
        if abs(error) > tol:
            if use_comp:
                if abs(raw_output) < min_speed:
                    final_output = math.copysign(min_speed, error)
            else:
                # 模拟死区：无补偿时，物理上电机不转
                if abs(raw_output) < deadzone_limit:
                    final_output = 0.0
                    if len(self.data_history) > 60: # 停留3秒则判定为卡死
                        self.finish_experiment("小车已陷入死区卡死（稳态误差）")
        else:
            final_output = 0.0
            self.finish_experiment("小车成功对准（收敛）")

        # 5. 执行指令
        msg = Twist()
        msg.angular.z = final_output
        self.cmd_pub.publish(msg)

        # 模拟反馈
        self.current_yaw += final_output * 0.05 

    def finish_experiment(self, reason):
        self.is_finished = True
        # 停止电机
        self.cmd_pub.publish(Twist())
        
        # --- 重点：直接在终端打印出可以直接复制的数据格式 ---
        print("\n" + "="*50)
        print(f"实验结束原因: {reason}")
        print("="*50)
        
        times = [d[0] for d in self.data_history]
        errors = [d[1] for d in self.data_history]
        
        print(f"Time_Data = {times}")
        print(f"Error_Data = {errors}")
        print("="*50)
        print(">>> 请复制上方数据到 Python 绘图脚本中。")
        print("="*50 + "\n")

def main(args=None):
    rclpy.init(args=args)
    node = TurnControlExperiment()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()