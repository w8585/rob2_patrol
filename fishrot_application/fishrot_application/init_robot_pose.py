# 发布位姿信息
from geometry_msgs.msg import PoseStamped # 消息接口
import rclpy
from rclpy.node import Node

class InitRobotPosePublisher(Node):
    def __init__(self):
        super().__init__('init_robot_pose')
        self.publisher = self.create_publisher(
            PoseStamped,
            '/initialpose',
            10
        )
        self.timer = self.create_timer(1.0,self.pub_init_pose)
    def pub_init_pose(self):
        initial_pose_msg = PoseStamped()

        initial_pose_msg.header.frame_id = "map" # 发布与map的关系
        initial_pose_msg.header.stamp = self.get_clock().now().to_msg()

        # 2. 设置初始位置（示例：map坐标系下 (0.0, 0.0, 0.0)）
        initial_pose_msg.pose.pose.position.x = 0.0
        initial_pose_msg.pose.pose.position.y = 0.0
        initial_pose_msg.pose.pose.position.z = 0.0
        
        # 3. 设置初始朝向（示例：朝X轴正方向，无旋转，四元数 w=1.0）
        initial_pose_msg.pose.pose.orientation.x = 0.0
        initial_pose_msg.pose.pose.orientation.y = 0.0
        initial_pose_msg.pose.pose.orientation.z = 0.0
        initial_pose_msg.pose.pose.orientation.w = 1.0

        # # 4. 设置协方差（表示初始位姿的置信度，可固定值）
        # 协方差矩阵是6x6，顺序：x, y, z, roll, pitch, yaw
        # initial_pose_msg.pose.covariance = [
        #     0.5, 0.0, 0.0, 0.0, 0.0, 0.0,  # x方向协方差
        #     0.0, 0.5, 0.0, 0.0, 0.0, 0.0,  # y方向协方差
        #     0.0, 0.0, 0.0, 0.0, 0.0, 0.0,  # z方向协方差（2D导航设为0）
        #     0.0, 0.0, 0.0, 0.0, 0.0, 0.0,  # roll（2D导航设为0）
        #     0.0, 0.0, 0.0, 0.0, 0.0, 0.0,  # pitch（2D导航设为0）
        #     0.0, 0.0, 0.0, 0.0, 0.0, 0.1   # yaw方向协方差
        # ]
        
        self.publisher.publish(initial_pose_msg)
        self.get_logger().info('Pub init pose!')

        # 发布后关闭定时器（仅发布一次）
        self.timer.cancel()

def main():
    rclpy.init()
    node = InitRobotPosePublisher()
    node.set_parameters([rclpy.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
    rclpy.spin(node)
    rclpy.shutdown()