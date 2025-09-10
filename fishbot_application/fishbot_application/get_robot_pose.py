# 导入ROS 2的Python客户端库，是使用ROS 2功能的基础
import rclpy
# 从rclpy.node模块导入Node类，Node是ROS 2节点的基类，自定义节点需继承此类
from rclpy.node import Node
# 从tf2_ros模块导入TransformListener和Buffer类
# Buffer用于存储坐标变换数据，TransformListener用于监听并更新Buffer中的变换
from tf2_ros import TransformListener, Buffer
# 从tf_transformations模块导入euler_from_quaternion函数
# 用于将四元数（ROS中常用的旋转表示）转换为欧拉角（更易理解的旋转表示：滚转、俯仰、偏航）
from tf_transformations import euler_from_quaternion


# 定义TFListener类，继承自Node，实现一个监听坐标变换的ROS 2节点
class TFListener(Node):

    def __init__(self):
        # 调用父类Node的构造函数，创建名为"tf2_listener"的节点
        super().__init__('tf2_listener')
        # 创建Buffer对象，用于存储获取到的坐标变换数据
        self.buffer = Buffer()
        # 创建TransformListener对象，监听坐标变换并将数据存入buffer，关联当前节点
        self.listener = TransformListener(self.buffer, self)
        # 创建定时器，每1秒触发一次get_transform方法（定时获取坐标变换）
        self.timer = self.create_timer(1, self.get_transform)

    # 定义获取坐标变换的方法，由定时器触发
    def get_transform(self):
        try:
            # 从buffer中查询坐标变换
            # 参数说明：
            # 'map'：目标坐标系（变换结果相对于此坐标系）
            # 'base_footprint'：源坐标系（需要变换的坐标系）
            # rclpy.time.Time(seconds=0)：获取最新的变换数据
            # rclpy.time.Duration(seconds=1)：超时时间1秒（1秒内未获取到则抛出异常）
            tf = self.buffer.lookup_transform(
                'map', 'base_footprint', rclpy.time.Time(seconds=0), rclpy.time.Duration(seconds=1))
            
            # 提取变换中的平移和旋转信息（transform包含translation和rotation）
            transform = tf.transform
            
            # 将四元数（x,y,z,w）转换为欧拉角（滚转roll, 俯仰pitch, 偏航yaw）
            rotation_euler = euler_from_quaternion([
                transform.rotation.x,
                transform.rotation.y,
                transform.rotation.z,
                transform.rotation.w
            ])
            
            # 打印日志信息，包含平移、四元数旋转和欧拉角旋转
            self.get_logger().info(
                f'平移:{transform.translation}, 旋转四元数:{transform.rotation}, 旋转欧拉角:{rotation_euler}')
        
        # 捕获所有异常（如获取变换超时、坐标系不存在等）
        except Exception as e:
            # 输出警告日志，说明无法获取坐标变换的原因
            self.get_logger().warn(f'不能够获取坐标变换，原因: {str(e)}')


# 定义主函数
def main():
    # 初始化ROS 2的Python客户端库
    rclpy.init()
    # 创建TFListener节点实例
    node = TFListener()
    # 运行节点，进入事件循环（处理定时器回调等）
    rclpy.spin(node)
    # 关闭ROS 2客户端库，释放资源
    rclpy.shutdown()


# 当脚本被直接运行时，执行main函数
if __name__ == '__main__':
    main()