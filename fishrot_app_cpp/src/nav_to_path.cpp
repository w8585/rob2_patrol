#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp" // 动作参数
#include "nav2_msgs/action/follow_waypoints.hpp"  // 传递参数
#include "geometry_msgs/msg/pose_stamped.hpp" // pose的参数
#include "tf2/LinearMath/Quaternion.h" // 四元数转换
#include "rosgraph_msgs/msg/clock.hpp"

#include <cmath>
#include <chrono>

using namespace std::chrono_literals;
using NavigetetoPath = nav2_msgs::action::FollowWaypoints;
using GoalHandlePose = rclcpp_action::ClientGoalHandle<NavigetetoPath>;

/*
action 
/navigate_to_pose [nav2_msgs/action/NavigateToPose]

ros2 interface show nav2_msgs/action/NavigateToPose
#goal definition
geometry_msgs/PoseStamped pose
string behavior_tree
---
#result definition
std_msgs/Empty result
---
geometry_msgs/PoseStamped current_pose
builtin_interfaces/Duration navigation_time
int16 number_of_recoveries
float32 distance_remaining
--ros-args -p use_sim_time:=true
*/

class Nav_to_path : public rclcpp::Node
{
private:
    void feedback_callback(
        GoalHandlePose::SharedPtr,
        const std::shared_ptr<const NavigetetoPath::Feedback> feedback
    )
    {
        RCLCPP_INFO(this->get_logger(), 
            "导航中：当前节点 = %d",
            feedback->current_waypoint
            );
    }

    void goal_response_callback(GoalHandlePose::SharedPtr futrue)
    {
        GoalHandlePose::SharedPtr goal_handle = futrue;
        if (!goal_handle)
        {
            RCLCPP_ERROR(this->get_logger(), "导航目标被服务器拒绝！");
            return ;
        }
        else
        {
            RCLCPP_INFO(this->get_logger(), "导航目标已接受，开始移动...");
        }
    }

    void result_callback(const GoalHandlePose::WrappedResult& result)
    {   
        switch (result.code)
        {
            case rclcpp_action::ResultCode::SUCCEEDED:
                RCLCPP_INFO(this->get_logger(), "导航成功！");
                break;
            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_ERROR(this->get_logger(), "导航失败：目标不可达/避障失败");
                break;
            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_WARN(this->get_logger(), "导航被取消");
                break;
            default:
                RCLCPP_ERROR(this->get_logger(), "导航结果未知");
                break;
        }
        rclcpp::shutdown();  // 导航结束后关闭节点
    }
    // 客户端对象
    rclcpp_action::Client<NavigetetoPath>::SharedPtr action_client_;

    rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_subscription_;
    bool clock_synced_ = false;
    rclcpp::Time last_clock_time_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr amcl_sub_;
    // 添加时钟回调函数
    void clock_callback(const rosgraph_msgs::msg::Clock::SharedPtr msg)
    {
        if (!clock_synced_) {
            clock_synced_ = true;
            RCLCPP_INFO(this->get_logger(), "✅ 收到时钟数据: %.3f 秒", 
                       msg->clock.sec + msg->clock.nanosec * 1e-9);
        }
        last_clock_time_ = rclcpp::Time(msg->clock);
    }
    
    // 修改等待函数
    bool wait_for_clock_sync(int timeout_seconds = 10)
    {
        RCLCPP_INFO(this->get_logger(), "等待仿真时钟同步...");
        
        // 创建正确的QoS配置（必须与Gazebo匹配！）
        rclcpp::QoS clock_qos(rclcpp::KeepLast(10));
        clock_qos.reliable();
        clock_qos.transient_local();  // 关键！必须与发布者匹配
        
        // 订阅/clock主题
        clock_subscription_ = this->create_subscription<rosgraph_msgs::msg::Clock>(
            "/clock", clock_qos,
            std::bind(&Nav_to_path::clock_callback, this, std::placeholders::_1));
        
        auto start_time = std::chrono::steady_clock::now();
        int wait_count = 0;
        
        while (rclcpp::ok() && !clock_synced_) {
            // 同时检查两种方式
            if (this->get_clock()->now().seconds() > 0.1) {
                clock_synced_ = true;
                break;
            }
            
            if (wait_count % 10 == 0) {  // 每1秒打印一次
                RCLCPP_INFO(this->get_logger(), "等待时钟数据... (已等待 %d 秒)", wait_count);
            }
            
            rclcpp::sleep_for(100ms);
            wait_count++;
            
            // 检查超时
            auto elapsed = std::chrono::steady_clock::now() - start_time;
            if (std::chrono::duration_cast<std::chrono::seconds>(elapsed).count() > timeout_seconds) {
                RCLCPP_ERROR(this->get_logger(), "等待时钟同步超时！");
                RCLCPP_ERROR(this->get_logger(), "请运行以下命令检查:");
                RCLCPP_ERROR(this->get_logger(), "  ros2 topic echo /clock --once");
                RCLCPP_ERROR(this->get_logger(), "  ros2 topic info /clock --verbose | grep -A5 'sim_time_test_cpp'");
                return false;
            }
            
            // 需要处理一些事件来接收消息
            rclcpp::spin_some(this->get_node_base_interface());
        }
        
        if (clock_synced_) {
            auto current_time = this->get_clock()->now();
            RCLCPP_INFO(this->get_logger(), "时钟同步完成！当前时间: %.3f 秒", 
                       current_time.seconds());
            return true;
        }
        
        return false;
    }

public:
    Nav_to_path() : Node("Nav_to_path")
    {
        // 等待仿真时钟同步（关键修复！）
        //  // 第一步：等待时钟同步
        if (!wait_for_clock_sync(10)) {
            // 超时处理 - 不调用shutdown，直接抛出异常或返回
            RCLCPP_FATAL(this->get_logger(), "时钟同步失败，节点即将退出");
            // 这里不调用rclcpp::shutdown()，让外部处理
            throw std::runtime_error("Failed to sync with simulation clock");
        }
        
        RCLCPP_INFO(this->get_logger(), "时钟同步完成！当前模拟时间: %.2f 秒",
                   this->get_clock()->now().seconds());
        
        // 传建动作服务器
        action_client_ = rclcpp_action::create_client<NavigetetoPath>(
            this,"/FollowWaypoints"
        );
        
        if(!action_client_->wait_for_action_server(10s)) {
            RCLCPP_ERROR(this->get_logger(), "action服务器未启动");
            rclcpp::shutdown();
            return;
        }
        auto c_time = this->get_clock()->now();
        RCLCPP_INFO(this->get_logger(), "action服务启动,当前模拟时间: %.2f 秒", 
                    c_time.seconds());

        auto goal = NavigetetoPath::Goal();
        // 设置控制器ID（固定为"FollowPath"，匹配Nav2配置）
        // 在构造Goal前，添加等待/clock同步的逻辑

        auto create_pose_x_y_w = [&](float x,float y,float ox,float oy,float oz)->geometry_msgs::msg::PoseStamped{
            geometry_msgs::msg::PoseStamped res;
            res.header.frame_id = "map";
            auto p_time = this->get_clock()->now();
            RCLCPP_INFO(this->get_logger(), "当前模拟时间: %.2f 秒", 
                    p_time.seconds());
             // Foxy版本必须这样手动转换
            res.header.stamp = p_time;
            RCLCPP_INFO(this->get_logger(), "当前stamp的模拟时间: %d 秒", 
                    res.header.stamp.sec);
            res.pose.position.x = x;
            res.pose.position.y = y;
            res.pose.position.z = 0.0;

            // 4. 补全朝向（四元数w=1.0，否则朝向未定义，Nav2拒绝目标）
            tf2::Quaternion q;
            q.setRPY(ox,oy,oz);
            q.normalize();
            res.pose.orientation.x = q.getX();
            res.pose.orientation.y = q.getY();
            res.pose.orientation.z = q.getZ();
            res.pose.orientation.w = q.getW();
            return res;
        };
        auto pose1 = create_pose_x_y_w(1.0,0.0,0.0,0.0,M_PI);
        RCLCPP_INFO(this->get_logger(), "pose1的x: %f ", 
                    pose1.pose.position.x);
        auto pose2 = create_pose_x_y_w(1.5,0.0,0.0,0.0,-M_PI);
        RCLCPP_INFO(this->get_logger(), "pose2的x: %f ", 
                    pose2.pose.position.x);
        auto pose3 = create_pose_x_y_w(0.0,0.0,0,0.0,M_PI / 2);

        
        goal.poses.clear();
        goal.poses.push_back(pose1);
        goal.poses.push_back(pose2);
        goal.poses.push_back(pose3);

        // 发送数据 注册回调（反馈/结果）
        auto send_goal_action = rclcpp_action::Client<NavigetetoPath>::SendGoalOptions();

        send_goal_action.goal_response_callback =
            std::bind(&Nav_to_path::goal_response_callback, this, std::placeholders::_1);
        send_goal_action.feedback_callback = 
            std::bind(&Nav_to_path::feedback_callback,this,std::placeholders::_1,std::placeholders::_2);
        send_goal_action.result_callback =
            std::bind(&Nav_to_path::result_callback,this,std::placeholders::_1);
        this->action_client_->async_send_goal(goal,send_goal_action);

    }
};
// --ros-args -p use_sim_time:=true
int main(int argc,char** argv)
{
    rclcpp::init(argc,argv);
    auto node = std::make_shared<Nav_to_path>();
    rclcpp::spin(node);
    rclcpp::shutdown();
}