#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "geometry_msgs/msg/transform.hpp" 
#include "tf2_geometry_msgs/tf2_geometry_msgs.h" // 消息类型转换 
#include "tf2/utils.h" // 提供欧拉角


using namespace std::chrono_literals;
class Robot_Pos_Getter : public rclcpp::Node
{
private:
    std::shared_ptr<tf2_ros::TransformListener> listener_;
    std::shared_ptr<tf2_ros::Buffer> buffer_;
    rclcpp::TimerBase::SharedPtr timer_;
public:
    Robot_Pos_Getter() : Node("robot_tf_getter")
    {
        buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        buffer_->setUsingDedicatedThread(true); // 关键：标记Buffer使用专用线程
        listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_,this,false);

        timer_ = this->create_wall_timer(1s,std::bind(
            &Robot_Pos_Getter::get_robot_pos,this
        ));
    }

    void get_robot_pos()
    {
        try{
            // 第一步：检查map坐标系是否存在，且能转换到base_link（超时2秒）
            bool can_transform = buffer_->canTransform(
                "map",          // 目标帧
                "base_footprint",    // 源帧
                tf2::TimePointZero,  // 最新时间
                std::chrono::seconds(2)  // 超时时间
            );

            if (!can_transform)
            {
                // RCLCPP_WARN(this->get_logger(), "map与base_link无变换关系,跳过本次查询");
                return;
            }

            const auto transform = this->buffer_->lookupTransform(
            "map","base_footprint",rclcpp::Time(0),rclcpp::Duration::from_seconds(1.0f)
            );
            auto translation = transform.transform.translation;
            auto rotation = transform.transform.rotation; // 四元
            double y,p,r;
            tf2::getEulerYPR(rotation,y,p,r);
            // RCLCPP_INFO(this->get_logger(),"平移:%f %f %f",translation.x,translation.y,translation.z);
            // RCLCPP_INFO(this->get_logger(),"旋转:%f %f %f",y,p,r);
            // RCLCPP_INFO(this->get_logger(),"旋转:%f %f %f",y,p,r);

        }
        catch(const std::exception &e){
            // std::cerr << e.what() << '\n';
            // RCLCPP_WARN(this->get_logger(),"%s",e.what());
        }
    }
};

int main(int argc,char** argv)
{
    rclcpp::init(argc,argv);
    auto node = std::make_shared<Robot_Pos_Getter>();
    rclcpp::spin(node);
    rclcpp::shutdown();
}