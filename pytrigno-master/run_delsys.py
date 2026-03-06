import sys
import os
import time

# ---------------------------------------------------------
# 1. 动态加载当前目录下的模块
# ---------------------------------------------------------
current_dir = os.path.dirname(os.path.abspath(__file__))
sys.path.append(current_dir)

try:
    # 注意：这里直接 import pytrigno，因为 U 盘里是 pytrigno.py
    from pytrigno import TrignoEMG
except ImportError:
    print("错误: 找不到 pytrigno.py。请确保该文件和本脚本在同一目录下。")
    sys.exit(1)

try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Float32MultiArray
except ImportError:
    print("错误: 找不到 ROS 2 环境。请先 source setup.bash")
    sys.exit(1)

# ---------------------------------------------------------
# 2. ROS 2 节点
# ---------------------------------------------------------
class DelsysNode(Node):
    def __init__(self, host_ip):
        super().__init__('delsys_driver_node')
        self.publisher_ = self.create_publisher(Float32MultiArray, '/delsys/emg', 10)
        
        self.get_logger().info(f'正在连接 Windows 主机: {host_ip} ...')
        
        # 配置参数
        # channel_range: (0, 15) 表示读取 0-15 共16个通道
        # samples_per_read: 每次读取多少个样本 (比如 20)
        # host: Windows IP
        try:
            self.dev = TrignoEMG(
                channel_range=(0, 15), 
                samples_per_read=20, 
                host=host_ip
            )
            self.dev.start()
            self.get_logger().info('连接成功！开始推流...')
        except Exception as e:
            self.get_logger().error(f'连接失败: {str(e)}')
            sys.exit(1)

        # 定时器频率计算：
        # 采样率 2000Hz，每次读 20 个样本 -> 每秒读 100 次 -> 0.01秒触发一次
        self.timer = self.create_timer(0.01, self.timer_callback)

    def timer_callback(self):
        try:
            # 读取数据
            data = self.dev.read()
            
            # data.shape 应该是 (16, 20) -> (通道数, 样本数)
            if data.size > 0:
                msg = Float32MultiArray()
                # 扁平化数据: [ch1_s1, ch1_s2... ch2_s1...]
                msg.data = data.flatten().tolist()
                self.publisher_.publish(msg)
        except Exception as e:
            self.get_logger().warn(f'读取异常: {e}')

    def stop_device(self):
        self.dev.stop()

def main():
    if len(sys.argv) < 2:
        print("用法: python3 run_delsys.py <Windows_IP>")
        return

    windows_ip = sys.argv[1]
    rclpy.init()
    node = DelsysNode(windows_ip)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_device()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()