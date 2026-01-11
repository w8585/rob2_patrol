#include "rclcpp/rclcpp.hpp"
#include "speak_interfaces/srv/speak_text.hpp"

class Speak_with_Text : public rclcpp::Node
{
// 需要一个服务节点 创建一个动作节点
private:
    rclcpp::Service<speak_interfaces::srv::SpeakText>::SharedPtr server_;
    
    void speak_fun(const std::string& text){
        // 使用 espeak 进行语音合成
        std::string command = "espeak -v zh \"" + text + "\"";
        int result = system(command.c_str()); // 转换为系统命令
        if(result != 0)
        {
            // aplay 失败 
            command = "espeak -v zh \"" + text + "\"";
            system(command.c_str());
        }

    }

    void speak_callback(const std::shared_ptr<speak_interfaces::srv::SpeakText::Request> request,
        std::shared_ptr<speak_interfaces::srv::SpeakText::Response> response)
    {
        RCLCPP_INFO(this->get_logger(),"得到的信息如下: %s",request->text.c_str());
        // 检查是否为空
        if(request->text.empty()){
            response->success = false;
            RCLCPP_WARN(this->get_logger(),"得到的信息为空");
            return ;
        }
        // 在新线程中执行语音合成，避免阻塞服务
        std::thread([this, text = request->text](){
            speak_fun(text);
        }).detach();
        response->success = true;
    }

public:
    Speak_with_Text() : Node("speak_server")
    {
        server_ = this->create_service<speak_interfaces::srv::SpeakText>("speak_text",
            std::bind(&Speak_with_Text::speak_callback,this,std::placeholders::_1, std::placeholders::_2));
    }

};

int main(int argc,char** argv)
{
    rclcpp::init(argc,argv);
    auto node = std::make_shared<Speak_with_Text>();
    rclcpp::spin(node);
    rclcpp::shutdown();
}