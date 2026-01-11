#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "builtin_interfaces/msg/time.hpp"
#include <chrono>
#include <iomanip>
#include <sstream>

using namespace std::chrono_literals;

class SimTimeTestNode : public rclcpp::Node
{
public:
    SimTimeTestNode() : Node("sim_time_test_cpp")
    {
        // 打印启动信息
        RCLCPP_INFO(this->get_logger(), "==================================================");
        RCLCPP_INFO(this->logger_, "C++ 仿真时间测试节点启动");
        RCLCPP_INFO(this->logger_, "==================================================");
        
        // 检查 use_sim_time 参数
        bool use_sim_time = this->get_parameter("use_sim_time").as_bool();
        
        RCLCPP_INFO(this->logger_, "参数配置: use_sim_time = %s", 
                   use_sim_time ? "true" : "false");
        
        if (!use_sim_time) {
            RCLCPP_WARN(this->logger_, "⚠️  use_sim_time 为 false!");
            RCLCPP_WARN(this->logger_, "   请通过以下方式设置:");
            RCLCPP_WARN(this->logger_, "   1. ros2 param set %s use_sim_time true", 
                       this->get_name());
            RCLCPP_WARN(this->logger_, "   2. 或启动时添加: --ros-args -p use_sim_time:=true");
        }
        
        // 初始化状态变量
        first_clock_received_ = false;
        static_time_counter_ = 0;
        last_clock_time_ = 0.0;
        
        // 创建 QoS 配置（可靠传输，保持最后一条消息）
        auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
        qos.reliable();
        qos.transient_local(); // 关键：匹配 Durability: TRANSIENT_LOCAL

        // 订阅 /clock 主题
        clock_subscription_ = this->create_subscription<rosgraph_msgs::msg::Clock>(
            "/clock",
            qos,
            std::bind(&SimTimeTestNode::clock_callback, this, std::placeholders::_1));
        
        RCLCPP_INFO(this->logger_, "已订阅 /clock 主题");
        
        // 创建定时器，每秒检查一次
        timer_ = this->create_wall_timer(
            1000ms,
            std::bind(&SimTimeTestNode::timer_callback, this));
        
        // 初始时间检查
        check_current_time("初始");
        
        // 初始化系统时间基准
        system_start_time_ = std::chrono::steady_clock::now();
    }

private:
    rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_subscription_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Logger logger_ = this->get_logger();
    
    // 状态变量
    bool first_clock_received_;
    int static_time_counter_;
    double last_clock_time_;
    std::chrono::steady_clock::time_point system_start_time_;
    
    void clock_callback(const rosgraph_msgs::msg::Clock::SharedPtr msg)
    {
        double clock_time = convert_to_seconds(msg->clock);
        
        if (!first_clock_received_) {
            first_clock_received_ = true;
            RCLCPP_INFO(this->logger_, "✅ 首次收到时钟数据!");
            RCLCPP_INFO(this->logger_, "   时钟时间: %.6f 秒", clock_time);
        }
        
        // 检查时间是否前进
        if (last_clock_time_ > 0.0) {
            const double epsilon = 1e-9;
            if (std::abs(clock_time - last_clock_time_) < epsilon) {
                static_time_counter_++;
                if (static_time_counter_ > 3) {
                    RCLCPP_WARN(this->logger_, 
                              "时钟时间停滞: %.6f 秒 (已持续 %d 秒)", 
                              clock_time, static_time_counter_);
                }
            } else {
                static_time_counter_ = 0;
            }
        }
        
        last_clock_time_ = clock_time;
    }
    
    void timer_callback()
    {
        // 获取当前仿真时间
        auto now = this->get_clock()->now();
        double sim_time = convert_to_seconds(now);
        
        // 获取系统时间
        auto system_now = std::chrono::steady_clock::now();
        auto system_elapsed = std::chrono::duration<double>(
            system_now - system_start_time_).count();
        
        std::stringstream ss;
        ss << std::fixed << std::setprecision(6);
        
        if (!first_clock_received_) {
            ss << "⏳ 等待时钟数据... 请确认:\n";
            ss << "   1. /clock 主题是否有发布者 (如: Gazebo, rosbag)\n";
            ss << "   2. 使用 'ros2 topic echo /clock' 检查数据\n";
            ss << "   3. 使用 'ros2 topic info /clock --verbose' 检查订阅者";
            RCLCPP_WARN(this->logger_, "%s", ss.str().c_str());
        } else if (sim_time < 1e-6) {
            ss << "❌ 收到时钟数据但时间仍为0!\n";
            ss << "   可能原因: 时钟发布的时间戳本身就是0\n";
            ss << "   检查时钟发布者的时间初始化";
            RCLCPP_ERROR(this->logger_, "%s", ss.str().c_str());
        } else {
            ss << "🕒 仿真时间: " << sim_time << " 秒 | ";
            ss << "系统运行: " << system_elapsed << " 秒";
            
            // 显示时间差（用于调试）
            double time_diff = system_elapsed - sim_time;
            if (std::abs(time_diff) > 1.0 && sim_time > 1.0) {
                ss << "\n   时间差 (系统-仿真): " << std::setprecision(3) << time_diff << " 秒";
            }
            
            RCLCPP_INFO(this->logger_, "%s", ss.str().c_str());
        }
        
        // 每5秒检查一次时钟主题状态
        static int check_counter = 0;
        if (check_counter++ % 5 == 0) {
            check_clock_topic_status();
        }
    }
    
    void check_current_time(const std::string& context)
    {
        auto now = this->get_clock()->now();
        double total_seconds = convert_to_seconds(now);
        
        std::stringstream ss;
        ss << context << "时钟时间: " 
           << now.seconds() << "." 
           << std::setw(9) << std::setfill('0') 
           << now.nanoseconds() << " 秒";
        
        if (total_seconds < 1e-6) {
            ss << " (≈0)";
        }
        
        RCLCPP_INFO(this->logger_, "%s", ss.str().c_str());
    }
    
    void check_clock_topic_status()
    {
        // 这里可以添加更详细的主题状态检查
        RCLCPP_DEBUG(this->logger_, "时钟状态检查 - 接收: %s, 最后时间: %.6f",
                    first_clock_received_ ? "是" : "否", last_clock_time_);
    }
    
    double convert_to_seconds(const builtin_interfaces::msg::Time& time)
    {
        return static_cast<double>(time.sec) + 
               static_cast<double>(time.nanosec) * 1e-9;
    }
    
    double convert_to_seconds(const rclcpp::Time& time)
    {
        auto seconds_nanos = time;
        return static_cast<double>(seconds_nanos.seconds()) + 
               static_cast<double>(seconds_nanos.nanoseconds()) * 1e-9;
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    
    // 创建节点
    auto node = std::make_shared<SimTimeTestNode>();
    
    RCLCPP_INFO(node->get_logger(), "节点创建完成，开始运行...");
    RCLCPP_INFO(node->get_logger(), "按 Ctrl+C 退出");
    
    rclcpp::spin(node);
    rclcpp::shutdown();
    
    return 0;
}