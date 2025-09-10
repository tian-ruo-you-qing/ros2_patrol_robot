# from build.autopatrol_robot.build.lib.autopatrol_robot import patrol_node
import rclpy
from unittest import result
# from networkx import navigable_small_world_graph
from sympy import N
from geometry_msgs.msg import PoseStamped,Pose
from nav2_simple_commander.robot_navigator import BasicNavigator,TaskResult
# 导入ROS 2的Python客户端库，是使用ROS 2功能的基础
# 从rclpy.node模块导入Node类，Node是ROS 2节点的基类，自定义节点需继承此类
from rclpy.node import Node
# 从tf2_ros模块导入TransformListener和Buffer类
# Buffer用于存储坐标变换数据，TransformListener用于监听并更新Buffer中的变换
from tf2_ros import TransformListener, Buffer
# 从tf_transformations模块导入euler_from_quaternion函数
# 用于将四元数（ROS中常用的旋转表示）转换为欧拉角（更易理解的旋转表示：滚转、俯仰、偏航）
from tf_transformations import euler_from_quaternion, quaternion_from_euler
from rclpy.duration import Duration
# 添加服务接口
from autopatrol_interfaces.srv import SpeechText
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2


class PatrolNode(BasicNavigator):
    def __init__(self, node_name='patrol_node', namespace=''):
        super().__init__(node_name, namespace)
        self.declare_parameter('initial_point',[0.0,0.0,0.0])
        self.declare_parameter('target_points',[0.0,0.0,0.0,1.0,1.0,1.57])
        self.initial_point_ = self.get_parameter('initial_point').value
        self.target_points = self.get_parameter('target_points').value

        # 实时位置获取 TF 相关定义
        self.buffer_ = Buffer()
        self.listener_ = TransformListener(self.buffer_, self)
        self.speach_client_ = self.create_client(SpeechText, 'speech_text')

        # 订阅与保存图像相关定义
        self.declare_parameter('image_save_path', '')
        self.image_save_path = self.get_parameter('image_save_path').value
        self.bridge = CvBridge()
        self.latest_image = None
        self.subscription_image = self.create_subscription(
            Image, '/camera_sensor/image_raw', self.image_callback, 10)

    def image_callback(self, msg):
        """
        将最新的消息放到 latest_image 中
        """
        self.latest_image = msg

    def record_image(self):
        """
        记录图像
        """
        if self.latest_image is not None:
          pose = self.get_current_pose()
          cv_image = self.bridge.imgmsg_to_cv2(self.latest_image)
          cv_image_path = f'{self.image_save_path}image_{pose.translation.x:3.2f}_{pose.translation.y:3.2f}.png'
          cv2.imwrite(cv_image_path, cv_image)

    def speech_text(self, text):
        """
        调用服务播放语音
        """
        while not self.speach_client_.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('语合成服务未上线，等待中。。。')

        request = SpeechText.Request()
        request.text = text
        future = self.speach_client_.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            result = future.result().result
            if result:
                self.get_logger().info(f'语音合成成功：{text}')
            else:
                self.get_logger().warn(f'语音合成失败：{text}')
        else:
            self.get_logger().warn('语音合成服务请求失败')

    def get_pose_by_xyyaw(self, x, y, yaw):
        """
        通过 x,y,yaw 合成 PoseStamped
        """
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x = x
        pose.pose.position.y = y
        rotation_quat = quaternion_from_euler(0, 0, yaw)
        pose.pose.orientation.x = rotation_quat[0]
        pose.pose.orientation.y = rotation_quat[1]
        pose.pose.orientation.z = rotation_quat[2]
        pose.pose.orientation.w = rotation_quat[3]
        return pose

    def init_robot_pose(self):
        """
        初始化机器人位姿
        """
        # 从参数获取初始化点
        self.initial_point_ = self.get_parameter('initial_point').value
        # 合成位姿并进行初始化
        # self.setInitialPose(self.get_pose_by_xyyaw(
        #     self.initial_point_[0], self.initial_point_[1], self.initial_point_[2]))
        init_pose = self.get_pose_by_xyyaw(
            self.initial_point_[0], self.initial_point_[1], self.initial_point_[2])
        self.setInitialPose(init_pose)
        # 等待直到导航激活
        self.waitUntilNav2Active()

    def get_target_points(self):
        """
        通过参数值获取目标点集合        
        """
        points = []
        self.target_points_ = self.get_parameter('target_points').value
        for index in range(int(len(self.target_points_)/3)):
            x = self.target_points_[index*3]
            y = self.target_points_[index*3+1]
            yaw = self.target_points_[index*3+2]
            points.append([x, y, yaw])
            self.get_logger().info(f'获取到目标点: {index}->({x},{y},{yaw})')
        return points
    
    def nav_to_pose(self, target_pose):
        """
        导航到指定位姿
        """
        self.waitUntilNav2Active()
        result = self.goToPose(target_pose)
        while not self.isTaskComplete():
            feedback = self.getFeedback()
            if feedback:
                self.get_logger().info(f'预计: {Duration.from_msg(feedback.estimated_time_remaining).nanoseconds / 1e9} s 后到达')
        # 最终结果判断
        result = self.getResult()
        if result == TaskResult.SUCCEEDED:
            self.get_logger().info('导航结果：成功')
        elif result == TaskResult.CANCELED:
            self.get_logger().warn('导航结果：被取消')
        elif result == TaskResult.FAILED:
            self.get_logger().error('导航结果：失败')
        else:
            self.get_logger().error('导航结果：返回状态无效')  

    def get_current_pose(self):
        """
        通过TF获取当前位姿
        """
        while rclpy.ok():
            try:
                tf = self.buffer_.lookup_transform(
                    'map', 'base_footprint', rclpy.time.Time(seconds=0), rclpy.time.Duration(seconds=1))
                transform = tf.transform
                rotation_euler = euler_from_quaternion([
                    transform.rotation.x,
                    transform.rotation.y,
                    transform.rotation.z,
                    transform.rotation.w
                ])
                self.get_logger().info(
                    f'平移:{transform.translation},旋转四元数:{transform.rotation}:旋转欧拉角:{rotation_euler}')
                return transform
            except Exception as e:
                self.get_logger().warn(f'不能够获取坐标变换，原因: {str(e)}')
                


def main():
    # 初始化ROS 2 Python客户端库（必须在使用其他ROS功能前调用，建立与ROS系统的连接）
    rclpy.init()

    # 创建PatrolNode节点实例（PatrolNode是自定义的巡逻节点类，封装了导航、语音、图像记录等功能）
    patrol = PatrolNode()

    # 调用语音播报方法，向用户提示"正在初始化位置"（语音反馈当前状态）
    patrol.speech_text(text='正在初始化位置')  # 注：speach应为speech，可能是拼写误差
    # rclpy.spin(patrol)

    # 调用机器人位姿初始化方法（从参数读取初始位置，设置机器人的起始位姿，如之前讨论的init_robot_pose逻辑）
    patrol.init_robot_pose()


    # 语音播报"位置初始化完成"（反馈初始化流程结束）
    patrol.speech_text(text='位置初始化完成')

    # 进入主循环：只要ROS 2系统正常运行（未收到关闭信号，如Ctrl+C），就持续执行巡逻逻辑
    while rclpy.ok():
        # 遍历所有巡逻目标点（get_target_points()返回预设的巡逻点列表，每个点包含x,y,yaw信息）
        for point in patrol.get_target_points():
            # 解析目标点的x坐标、y坐标、yaw朝向角（从列表/元组中提取对应位置的元素）
            x, y, yaw = point[0], point[1], point[2]
            
            # 调用get_pose_by_xyyaw方法，将x,y,yaw转换为ROS标准的PoseStamped位姿消息（带坐标系信息）
            target_pose = patrol.get_pose_by_xyyaw(x, y, yaw)
            
            # 语音播报，告知用户即将前往的目标点坐标（增强人机交互）
            patrol.speech_text(text=f'准备前往目标点{x},{y}')
            
            # 调用导航方法，控制机器人移动到target_pose对应的位置（内部可能包含路径规划、运动控制等逻辑）
            patrol.nav_to_pose(target_pose)
            
            # 到达目标点后，语音提示已到达并准备记录图像
            patrol.speech_text(text=f"已到达目标点{x},{y},准备记录图像")
            
            # 调用图像记录方法（可能触发相机拍摄并保存图像，用于巡逻过程中的环境记录）
            patrol.record_image()
            
            # 语音提示图像记录完成，当前目标点任务结束
            patrol.speech_text(text=f"图像记录完成")

if __name__ == '__main__':
    main()
