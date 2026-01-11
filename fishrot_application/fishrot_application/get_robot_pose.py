import rclpy
from rclpy.node import Node
from tf2_ros import TransformListener, Buffer 
import transforms3d

class RobotPoseGetter(Node):
    def __init__(self):
        super().__init__('robot_pose_getter')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.timer = self.create_timer(1.0,self.get_robot_pose)

    def get_robot_pose(self):
        try:
            result = self.tf_buffer.lookup_transform(
                'map','base_footprint',rclpy.time.Time(seconds=0),rclpy.time.Duration(seconds=1.0)
            )
            transform = result.transform

            translation = transform.translation
            rotation = transform.rotation
            rotatin_euler = transforms3d.euler.quat2euler([rotation.w,rotation.x,rotation.y,rotation.z])
            self.get_logger().info(
                f'平移: {translation} '
            )
        except Exception as e:
            self.get_logger().warn(f'获取坐标失败原因:{str(e)}')

def main():
    rclpy.init()
    node = RobotPoseGetter()
    rclpy.spin(node)
    rclpy.shutdown()
