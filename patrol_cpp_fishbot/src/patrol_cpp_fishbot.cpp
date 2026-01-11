#include "rclcpp/rclcpp.hpp"
#include "rclcpp/parameter.hpp" // 参数头文件
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h" // 提供欧拉角
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp" // 初始化的消息接口
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include <chrono>
#include <memory>
#include <thread>
#include "speak_interfaces/srv/speak_text.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "cv_bridge/cv_bridge.h" // ros图像转opencv
#include "opencv2/opencv.hpp" // 储存opencv图像
using namespace std::chrono_literals;
using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>;
/*
实现姿态初始化-数据由文件中获取 循环节点-根据文件参数读取循环的节点 
到达节点-需要得到当前的位置 后实现语音播报 并订阅camera节点 保存图片

*/

class Patrol_Fishbot : public rclcpp::Node
{
private:
    // 状态枚举
    enum class RobotState {
        INITIALIZING,
        WAITING_FOR_NAV_SERVER,
        NAVIGATING,
        IDLE,
        ERROR
    };
    RobotState cur_state = RobotState::INITIALIZING;
    std::vector<double> position_{0.0,0.0,0.0},init_position; // 位置 x，y，yaw 因为在二维移动
    std::vector<double> target_points;

    // 坐标获取 需要buffer listen
    std::shared_ptr<tf2_ros::Buffer> buffer_;
    std::shared_ptr<tf2_ros::TransformListener> listener_;
    rclcpp::TimerBase::SharedPtr tf_timer_;

    // 初始化坐标
    bool initialization_complete_ = false;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_pose_pulisher;
    rclcpp::TimerBase::SharedPtr init_pose_timer_;

    // 调用跟踪路径规划点
    int patrol_times = 0;
    rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr nav2_pose_client_;
    rclcpp::TimerBase::SharedPtr main_timer_;
    std::shared_future<GoalHandleNavigateToPose::SharedPtr> goal_handle_future_;

    bool nav_server_ready_ = false;
    // 主程序 轮训状态 用于进行下一步的动作
    int current_target_index_ = 0;
    int patrol_cycle_count_ = 0;

    // 语音
    rclcpp::Client<speak_interfaces::srv::SpeakText>::SharedPtr speak_client_;

    // 图片
    std::string image_path_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr imag_subs_;
    cv::Mat latest_image_; // 最新的图像帧 opencv
    std::mutex image_mutex; // 互斥锁 保证图片操作

    void main_state_machine_callback()
    {
        // 主程序 回调 用于状态判断
        switch (this->cur_state)
        {
            case RobotState::INITIALIZING:
                // 进入初始化 也就是 initposetimer 处理
                break;
            case RobotState::WAITING_FOR_NAV_SERVER:
                // 等待服务器上线
                if(nav2_pose_client_->wait_for_action_server(1s)){
                    RCLCPP_INFO(this->get_logger(), "导航服务器已就绪");
                    nav_server_ready_ = true;
                    cur_state = RobotState::IDLE;
                    start_patrol();
                } else {
                    RCLCPP_WARN(this->get_logger(), "等待服务器上线...");
                }
                break;
            case RobotState::NAVIGATING:
                // 等待处理
                break;
            case RobotState::IDLE:
                // 空闲状态
                break;
            case RobotState::ERROR:
                RCLCPP_ERROR(this->get_logger(), "系统处于错误状态");
                main_timer_->cancel();
                break;
        }
    }

    bool get_current_position(std::vector<double> &position,int max_attempts = 3)
    {
        // 非阻塞 读取 用于初始化坐标 或者 其余 方式
       for(int i = 0;i < max_attempts;i ++)
       {
            try
            {
                geometry_msgs::msg::TransformStamped transform_cur;
                transform_cur = buffer_->lookupTransform(
                    "map","base_footprint",tf2::TimePointZero,  // 使用最新可用的变换（无需等待特定时间）
                    100ms
                );
                position[0] = transform_cur.transform.translation.x;
                position[1] = transform_cur.transform.translation.y;
                tf2::Quaternion temp_rotation(
                    transform_cur.transform.rotation.x,
                    transform_cur.transform.rotation.y,
                    transform_cur.transform.rotation.z,
                    transform_cur.transform.rotation.w
                );
                
                tf2::Matrix3x3 m(temp_rotation);
                double roll, pitch, yaw;
                m.getRPY(roll, pitch, yaw);
                position[2] = yaw;
                return true;
            }
            catch(const tf2::TransformException& ex)
            {
                RCLCPP_WARN_THROTTLE(
                    this->get_logger(), 
                    *this->get_clock(), 
                    1000, 
                    "获取位置失败 (尝试 %d/%d): %s", 
                    i + 1, max_attempts, ex.what()
                );
                if(i == max_attempts - 1){
                    return false;
                }

                std::this_thread::sleep_for(100ms);
            }
       }
       return false;
    }

    void tf_update_callback(){
        // 更新位置参数
        std::vector<double> current_pos(3);
        if (get_current_position(current_pos)) {
            position_ = current_pos;
        }
    }

    void correct_yaml()
    {
        // 检查 文件读取的内容
        size_t init_size = init_position.size();
        if(init_size != 3)
        {
            RCLCPP_ERROR(this->get_logger(),"检查传入文件内容 初始点数组需要提供三个参数");
            cur_state = RobotState::ERROR;
        }else
        {   
            RCLCPP_INFO(this->get_logger(),"初始点信息 x:%f,y:%f,yaw:%f",init_position[0],init_position[1],init_position[2]);
        }

        size_t target_size = target_points.size();
        if(target_size % 3 != 0 || target_size == 0)
        {
            RCLCPP_ERROR(this->get_logger(),"检查传入文件内容 目标点数组需要是三的倍数");
            cur_state = RobotState::ERROR;
        }else
        {   
            RCLCPP_INFO(this->get_logger(),"共%ld个目标点",target_size);

            for(int i = 0;i < int(target_size / 3);i ++){
                RCLCPP_INFO(this->get_logger(),"第%d目标点信息 x:%f,y:%f,yaw:%f",
                i,target_points[0 + i * 3],target_points[1 + i * 3],target_points[2 + i * 3]);
            }
        }
    }

    void init_rob_pose()
    {
        double x,y,yaw;
        x = init_position[0];
        y = init_position[1];
        yaw = init_position[2];

        geometry_msgs::msg::PoseWithCovarianceStamped init_pose;
        init_pose.header.frame_id = "map";
        init_pose.header.stamp = this->get_clock()->now();
        init_pose.pose.pose.position.x = x;
        init_pose.pose.pose.position.y = y;
        init_pose.pose.pose.position.z = 0.0;

        tf2::Quaternion q;
        q.setRPY(0.0,0.0,yaw);
        init_pose.pose.pose.orientation.x = q.x();
        init_pose.pose.pose.orientation.y = q.y();
        init_pose.pose.pose.orientation.z = q.z();
        init_pose.pose.pose.orientation.w = q.w();
        init_pose_pulisher->publish(init_pose);
        RCLCPP_INFO(this->get_logger(),"发布初始化坐标 时间:%d",init_pose.header.stamp.sec);
    }   

    void init_retry_callback()
    {
        if(initialization_complete_)
        {
            init_pose_timer_->cancel();
            RCLCPP_INFO(this->get_logger(), "初始化完成");
            cur_state = RobotState::WAITING_FOR_NAV_SERVER;
            return ;
        }
        static int retry_count = 0;
        const int max_retry = 10;
        if(retry_count > max_retry){
            RCLCPP_ERROR(this->get_logger(), "初始化失败，达到最大重试次数");
            init_pose_timer_->cancel();
            cur_state = RobotState::ERROR;
            return;
        }
        retry_count ++;
        // 检查当前位置 和 初始点
        std::vector<double> cur_pos(3);
        if(this->get_current_position(cur_pos))
        {
            double dx = cur_pos[0] - init_position[0];
            double dy = cur_pos[1] - init_position[1];
            if(sqrt(dx * dx + dy * dy) < 0.5){
                RCLCPP_INFO(this->get_logger(),("初始化验证成功，当前位置接近初始位置"));
                initialization_complete_ = true;
            } else{
                init_position = cur_pos;
                init_rob_pose();
                retry_count++;
                RCLCPP_INFO(
                    this->get_logger(),
                    "初始化重试 %d/%d,当前位置距离目标: %.2f米",
                    retry_count, max_retry, sqrt(dx * dx + dy * dy)
                );
            }
        } else{
            init_rob_pose();
            retry_count++;
            RCLCPP_INFO(this->get_logger(), "初始化重试 %d/%d,无法获取当前位置", retry_count, max_retry);
        }
    }

    void wait_action_server()
    {
        while(!this->nav2_pose_client_->wait_for_action_server(5s)){
            RCLCPP_WARN(this->get_logger(),"动作服务器还未上线!!");
        }
        RCLCPP_INFO(this->get_logger(),"服务器连接!!");
    }

    void nav2_point_feedback_callback(GoalHandleNavigateToPose::SharedPtr,
        const std::shared_ptr<const nav2_msgs::action::NavigateToPose::Feedback> feedback)
    {
        double remain_distance = feedback->distance_remaining;
        RCLCPP_DEBUG(this->get_logger(),"剩余%f米距离",remain_distance);
    }
    void nav2_goal_response_callback(GoalHandleNavigateToPose::SharedPtr goal_handle)
    {
        if (!goal_handle)
        {
            RCLCPP_ERROR(this->get_logger(), "导航目标被服务器拒绝！");
            cur_state = RobotState::IDLE;
        }
        else
        {
            cur_state = RobotState::NAVIGATING;
            RCLCPP_INFO(this->get_logger(), "导航目标已接受，开始移动...");
        }
    }
    void nav2_result_callback(const GoalHandleNavigateToPose::WrappedResult &result)
    {
        cur_state = RobotState::IDLE;
        switch (result.code)
        {
            case rclcpp_action::ResultCode::SUCCEEDED:
                RCLCPP_INFO(this->get_logger(), "导航成功！");
                on_navigation_success(); // 到达点执行程序
                break;
            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_ERROR(this->get_logger(), "导航失败：目标不可达/避障失败");
                on_navigation_failure();
                break;
            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_WARN(this->get_logger(), "导航被取消");
                // on_navigation_failure();
                break;
            default:
                RCLCPP_ERROR(this->get_logger(), "导航结果未知");
                on_navigation_failure();
                break;
        }
    }

    bool nav_to_point(double x, double y, double yaw)
    {
        if (!nav_server_ready_) {
            RCLCPP_WARN(this->get_logger(), "导航服务器未就绪");
            return false;
        }
        nav2_msgs::action::NavigateToPose::Goal goal_;
        goal_.pose.header.frame_id = "map";
        goal_.pose.header.stamp = this->now();
        goal_.pose.pose.position.x = x;
        goal_.pose.pose.position.y = y;

        tf2::Quaternion q_;
        q_.setRPY(0.0,0.0,yaw);
        goal_.pose.pose.orientation.x = q_.x();
        goal_.pose.pose.orientation.y = q_.y();
        goal_.pose.pose.orientation.z = q_.z();
        goal_.pose.pose.orientation.w = q_.w();

        rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions option_;
        option_.feedback_callback = std::bind(&Patrol_Fishbot::nav2_point_feedback_callback,
            this,std::placeholders::_1,std::placeholders::_2);
        option_.goal_response_callback = std::bind(&Patrol_Fishbot::nav2_goal_response_callback,
            this,std::placeholders::_1);
        option_.result_callback = std::bind(&Patrol_Fishbot::nav2_result_callback,
            this,std::placeholders::_1);

        try {
            goal_handle_future_ = nav2_pose_client_->async_send_goal(goal_, option_);
            RCLCPP_INFO(this->get_logger(), "已发送导航目标");
            return true;
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "发送导航目标失败: %s", e.what());
            return false;
        }
    }

    void pub_speak_text(const std::string& text)
    {
        while(!speak_client_->wait_for_service(1s)){
            RCLCPP_INFO(this->get_logger(),"等待语言上线。。。");
        }
        auto request = std::make_shared<speak_interfaces::srv::SpeakText::Request>();
        request->text = text;
        // auto futrue = speak_client_->async_send_request(request);

        // auto response = futrue.get();
        using ServiceResponseFuture = rclcpp::Client<speak_interfaces::srv::SpeakText>::SharedFuture;

        // 方式1：使用lambda表达式作为回调函数（推荐，简洁直观）
        auto speak_response_callback = [this](ServiceResponseFuture future) {
            // 回调函数中获取响应（此处的get()不会阻塞主执行器，仅获取已完成的结果）
            try
            {
                auto response = future.get();
                RCLCPP_INFO(this->get_logger(), "语音播报结果：%d", response->success);
            }
            catch (const std::exception& e)
            {
                RCLCPP_ERROR(this->get_logger(), "语音播报服务调用失败：%s", e.what());
            }
        };

        // 4. 调用带回调的async_send_request（两个参数：request + 回调函数）
        speak_client_->async_send_request(request, speak_response_callback);
    }

    void on_navigation_success()
    {
        // 到达目标点后的操作
        RCLCPP_INFO(this->get_logger(), "到达目标点 %d，执行任务...", current_target_index_);
        // TODO: 在这里添加语音播报、拍照等操作
        pub_speak_text("到达第" + std::to_string(current_target_index_) + "点");
        
        // 短暂停留
        std::this_thread::sleep_for(1s);
        pub_speak_text("准备拍照");
        take_photo();
        // 前往下一个目标点
        go_to_next_target();
    }

    void on_navigation_failure()
    {
        RCLCPP_WARN(this->get_logger(), "导航失败，重试当前目标点");
        // 重试当前目标点
        send_current_target();
    }

    void send_current_target()
    {   
        if(current_target_index_ * 3 + 2 >= int(target_points.size())){
            // 完成一个周期
            patrol_cycle_count_ ++;
            if(patrol_cycle_count_ >= patrol_times){
                RCLCPP_INFO(this->get_logger(), "巡逻完成");
                main_timer_->cancel();
                return;
            }
            current_target_index_ = 0;
            RCLCPP_INFO(this->get_logger(), "开始第 %d 个巡逻周期", patrol_cycle_count_ + 1);
        }
        
        double x = target_points[current_target_index_ * 3];
        double y = target_points[current_target_index_ * 3 + 1];
        double yaw = target_points[current_target_index_ * 3 + 2];
        RCLCPP_INFO(
            this->get_logger(),
            "前往目标点 %d: (%.2f, %.2f, %.2f)",
            current_target_index_, x, y, yaw
        );

        if(!nav_to_point(x,y,yaw)){
            RCLCPP_ERROR(this->get_logger(), "发送目标点失败");
            // 重试
            std::this_thread::sleep_for(1s);
            send_current_target();
        }
    }

    void go_to_next_target()
    {
        current_target_index_ ++;
        send_current_target();
    }

    void imag_callback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        // 更新最新图片
        try{
            cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg,sensor_msgs::image_encodings::BGR8);
            std::lock_guard<std::mutex> lock(image_mutex); // 加锁 避免同时操作
            latest_image_ = cv_ptr->image.clone();
        } catch (const cv_bridge::Exception& e){
            RCLCPP_ERROR(this->get_logger(),"cv_bridge转换失败: %s",e.what());
        }
    }

    void take_photo(){
        // 将最新图片储存下来
        std::lock_guard<std::mutex> lock(image_mutex);
        if(latest_image_.empty()){
            RCLCPP_ERROR(this->get_logger(),"图片为空 无法储存");
            return ;
        }
        // 生成名字
        std::time_t now = std::time(nullptr);
        char time_buf[20];
        std::strftime(time_buf,sizeof(time_buf),"%Y%m%d_%H%M%S", std::localtime(&now));
        std::string image_filename = "patrol_time" + std::to_string(patrol_cycle_count_ + 1) + "cur_point" +
                        std::to_string(current_target_index_ + 1) + std::string(time_buf) + ".jpg";
        std::string photo_path = image_path_ + image_filename;

        if (cv::imwrite(photo_path, latest_image_)) {
            RCLCPP_INFO(this->get_logger(), "拍照成功，图像已保存至：%s", photo_path.c_str());
        } else {
            RCLCPP_ERROR(this->get_logger(), "拍照失败，无法保存图像至：%s", photo_path.c_str());
        }
    }
public:
    Patrol_Fishbot() : Node("patrol_fishbot")
    {
        this->set_parameter(rclcpp::Parameter("use_sim_time", true));

        declare_parameter<std::vector<double>>("init_pose",{0.0,0.0,0.0});
        declare_parameter<std::vector<double>>("target_points",{0.0,0.0,0.0});
        declare_parameter<int>("patrol_times",1);
        declare_parameter<std::string>("image_path","./"); // 默认储存在当前文件夹


        patrol_times = get_parameter("patrol_times").as_int();
        init_position = get_parameter("init_pose").as_double_array();
        target_points = get_parameter("target_points").as_double_array();
        image_path_ = get_parameter("image_path").as_string();
        correct_yaml();
        if (cur_state == RobotState::ERROR) {
            RCLCPP_FATAL(this->get_logger(), "参数错误，节点无法启动");
            return;
        }

        this->init_pose_pulisher = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose", 10);

        buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);  

        nav2_pose_client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(this,"/navigate_to_pose");
        
        speak_client_ = this->create_client<speak_interfaces::srv::SpeakText>("speak_text");

        imag_subs_ = this->create_subscription<sensor_msgs::msg::Image>("/depth_camera/image_raw",1,
                std::bind(&Patrol_Fishbot::imag_callback,this,std::placeholders::_1));

        // 创建定时器
        init_pose_timer_ = this->create_wall_timer(
            2s, std::bind(&Patrol_Fishbot::init_retry_callback, this)
        );
        
        main_timer_ = this->create_wall_timer(
            1s, std::bind(&Patrol_Fishbot::main_state_machine_callback, this)
        );
        
        tf_timer_ = this->create_wall_timer(
            500ms, std::bind(&Patrol_Fishbot::tf_update_callback, this)
        );
        

        RCLCPP_INFO(this->get_logger(), "巡逻节点启动完成");

    }
    void init_position_func(){
        // this->init_pose_timer_ = this->create_wall_timer(1s,std::bind(&Patrol_Fishbot::init_rob_pose,this));
        init_rob_pose();
    }
    void start_patrol()
    {
        if (target_points.empty()) {
            RCLCPP_ERROR(this->get_logger(), "没有目标点可巡逻");
            return;
        }
        
        patrol_cycle_count_ = 0;
        current_target_index_ = 0;
        
        RCLCPP_INFO(this->get_logger(), "开始巡逻，总共 %d 个周期", patrol_times);
        
        send_current_target();
    }
    
};

int main(int argc,char** argv)
{
    rclcpp::init(argc,argv);
    auto node = std::make_shared<Patrol_Fishbot>();
    std::this_thread::sleep_for(2s);
    rclcpp::spin(node);
    rclcpp::shutdown();
}
// ros2 run patrol_cpp_fishbot patrol_cpp_fishbot --ros-args --params-file /home/rh/ros2_ws/class3/chapt7/chapt7_ws/src/patrol_cpp_fishbot/config/patrol_fishbot.yaml