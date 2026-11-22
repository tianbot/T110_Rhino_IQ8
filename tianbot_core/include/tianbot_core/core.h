#ifndef __CORE_H__
#define __CORE_H__

#include "rclcpp/rclcpp.hpp"
#include "boost/bind.hpp"
#include "boost/function.hpp"
#include "string.h"
#include "std_msgs/msg/string.hpp"
#include "tianbot_core/srv/debug_cmd.hpp"
#include <string>
#include "serial.h"
#include "udp.h"
#include "comm_if.h"
#include "boost/bind.hpp"
#include "boost/function.hpp"

using namespace boost;

#define DEFAULT_SERIAL_BAUDRATE 460800
#define DEFAULT_CLIENT_PORT 8888
#define DEFAULT_SERVER_PORT 6666
#define DEFAULT_TYPE "omni"
#define DEFAULT_TYPE_VERIFY true

using namespace std;
using namespace boost;

class TianbotCore
{
public:
    // 类内初始化：open() 里会 new Serial()/new Udp()，但通信故障自愈路径会先
    // delete 再 open()。给 nullptr 默认值可让「未 open 就访问」表现为判空失败，
    // 而不是读到栈上的垃圾指针
    CommInterface *comm_inf_{nullptr};
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr debug_result_pub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr debug_cmd_sub_;
    rclcpp::Service<tianbot_core::srv::DebugCmd>::SharedPtr debug_cmd_srv_;
    rclcpp::TimerBase::SharedPtr heartbeat_timer_;
    rclcpp::TimerBase::SharedPtr communication_timer_;
    rclcpp::Node::SharedPtr node;

    bool debugResultFlag_{false};
    string debugResultStr_;
    bool initDone_{false};

    TianbotCore(const std::shared_ptr<rclcpp::Node> &nh);
    void checkDevType(void);
    virtual void tianbotDataProc(unsigned char *buf, int len) = 0;
    void open(void);
    virtual ~TianbotCore()
    {
        // comm_inf_ 是 new 出来的（Serial/Udp），之前析构是空实现，导致：
        //   1) ~Serial() 从不调用 -> close() 从不执行 -> fd 从不关闭
        //   2) 接收线程（detached）仍在 select/read 循环里
        //   3) 线程下一次收到数据，调用 boost::bind 绑定的 this->dataProc
        //   4) this 已释放 -> SIGSEGV / pure virtual method called
        // 这是 tianbot_core 退出 100% 崩溃的根因。
        if (comm_inf_)
        {
            delete comm_inf_;
            comm_inf_ = nullptr;
        }
    }

private:

    void dataProc(uint8_t *data, unsigned int data_len);
    void heartCallback();
    void communicationErrorCallback();
    void debugCmdCallback(const std_msgs::msg::String::ConstSharedPtr &msg);
    bool debugCmdSrv(const std::shared_ptr<tianbot_core::srv::DebugCmd::Request> req, 
                            std::shared_ptr<tianbot_core::srv::DebugCmd::Response> res);

    rclcpp::Service<tianbot_core::srv::DebugCmd>::SharedPtr param_set_;
};

#endif
