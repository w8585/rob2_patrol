#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp" // 动作参数
#include "nav2_msgs/action/navigate_to_pose.hpp"  // 传递参数
#include "geometry_msgs/msg/pose_stamped.hpp" // pose的参数
#include <chrono>

using namespace std::chrono_literals;
using NavigetetoPose = nav2_msgs::action::NavigateToPose;
using GoalHandlePose = rclcpp_action::ClientGoalHandle<NavigetetoPose>;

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
*/

class Nav_to_point : public rclcpp::Node
{
private:
    void feedback_callback(
        GoalHandlePose::SharedPtr,
        const std::shared_ptr<const NavigetetoPose::Feedback> feedback
    )
    {
        RCLCPP_INFO(this->get_logger(), 
            "导航中：剩余距离 = %.2f 米，当前时间 = %d",
            feedback->distance_remaining,
            feedback->navigation_time.sec);
    }

    void goal_response_callback(GoalHandlePose::SharedPtr futrue)
    {
        GoalHandlePose::SharedPtr goal_handle = futrue;
        if (!goal_handle)
        {
            RCLCPP_ERROR(this->get_logger(), "导航目标被服务器拒绝！");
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
    rclcpp_action::Client<NavigetetoPose>::SharedPtr action_client_;
public:
    Nav_to_point() : Node("Nav_to_point")
    {
        // 传建动作服务器
        action_client_ = rclcpp_action::create_client<NavigetetoPose>(
            this,"/navigate_to_pose"
        );
        // 等待action服务器上线
        if(!action_client_->wait_for_action_server(10s))
        {
            // 等待10s
            RCLCPP_ERROR(this->get_logger(),"action服务器未启动");
            rclcpp::shutdown();
            return ;
        }
        RCLCPP_INFO(this->get_logger(),"action服务启动");
        auto goal = NavigetetoPose::Goal();
        goal.pose.header.frame_id = "map";
        goal.pose.header.stamp = this->get_clock()->now();
        goal.pose.pose.position.x = 1.0;
        goal.pose.pose.position.y = 0.0;
        // 4. 补全朝向（四元数w=1.0，否则朝向未定义，Nav2拒绝目标）
        goal.pose.pose.orientation.w = 1.0;
        // 发送数据 注册回调（反馈/结果）
        auto send_goal_action = rclcpp_action::Client<NavigetetoPose>::SendGoalOptions();

        send_goal_action.goal_response_callback =
            std::bind(&Nav_to_point::goal_response_callback, this, std::placeholders::_1);
        send_goal_action.feedback_callback = 
            std::bind(&Nav_to_point::feedback_callback,this,std::placeholders::_1,std::placeholders::_2);
        send_goal_action.result_callback =
            std::bind(&Nav_to_point::result_callback,this,std::placeholders::_1);
        this->action_client_->async_send_goal(goal,send_goal_action);
        
    }
};

int main(int argc,char** argv)
{
    rclcpp::init(argc,argv);
    auto node = std::make_shared<Nav_to_point>();
    rclcpp::spin(node);
    rclcpp::shutdown();
}