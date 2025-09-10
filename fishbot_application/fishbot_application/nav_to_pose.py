from unittest import result
# from networkx import navigable_small_world_graph
from sympy import N
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator
import rclpy


def main():
    # 初始化ROS 2的Python客户端库（rclpy），是ROS 2节点运行的必要准备步骤
    rclpy.init()
    
    # 创建一个BasicNavigator实例（Nav2导航栈中的基础导航类），用于控制机器人导航
    navigator = BasicNavigator()
    
    # 等待Nav2导航系统（包括规划器、控制器等模块）启动并激活
    navigator.waitUntilNav2Active()

    # 创建一个PoseStamped类型的对象，用于存储带时间戳和坐标系的位姿信息
    goal_pose = PoseStamped()
    
    # 设置位姿信息的坐标系为"map"（地图坐标系），表示该位姿是相对于地图的
    goal_pose.header.frame_id = 'map'
    
    # 设置位姿的时间戳为导航器当前的时间（转换为ROS消息格式的时间）
    goal_pose.header.stamp = navigator.get_clock().now().to_msg()
    
    # 设置初始位姿的x坐标为0.0（在map坐标系下）
    goal_pose.pose.position.x = 2.0
    
    # 设置初始位姿的y坐标为0.0（在map坐标系下）
    goal_pose.pose.position.y = 1.0
    
    # 设置初始位姿的朝向（四元数），w=1.0且x=y=z=0表示"零旋转"（无任何转向）
    goal_pose.pose.orientation.w = 1.0
    
    # 将上述定义的初始位姿设置给导航器，告知导航系统机器人的起始位置和朝向
    # navigator.setInitialPose(goal_pose)
    
    navigator.goToPose(goal_pose)
    
    while not navigator.isTaskComplete():
        feedback =navigator.getFeedback()
        navigator.get_logger().info(f"剩余距离:{feedback.distance_remaining}")
        # navigator.cancelTask()
    result = navigator.getResult()
    navigator.get_logger().info(f"导航结果:{result}")
    
    
    # # 运行导航器节点，进入事件循环以处理导航相关的回调和消息（保持节点运行）
    # rclpy.spin(navigator)
    
    # # 关闭ROS 2客户端库，释放资源，结束程序
    # rclpy.shutdown()

if __name__ == '__main__':
    main()
