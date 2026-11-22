#include "core.h"
#include <rclcpp/rclcpp.hpp>

#include "ackermann.h"
#include "differential.h"
#include "omni.h"
#include "rover.h"
#include "chassis.h"

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("tianbot_core");

    std::string type;
    bool type_verify;

    TianbotCore *core = nullptr;

    // 给空串默认值：Jazzy 下对未初始化的参数调用 get_parameter 会抛
    // ParameterUninitializedException，而非返回 false，需避开
    node->declare_parameter("serial_port", "");
    node->declare_parameter("client_ip", "");
    node->declare_parameter("type",  rclcpp::PARAMETER_STRING);
    node->declare_parameter("type_verify", rclcpp::PARAMETER_BOOL);
    node->declare_parameter("base_frame", rclcpp::PARAMETER_STRING);
    node->declare_parameter("odom_frame", rclcpp::PARAMETER_STRING);
    node->declare_parameter("imu_frame", rclcpp::PARAMETER_STRING);
    node->declare_parameter("publish_tf",rclcpp::PARAMETER_BOOL);

    if (!node->get_parameter("type", type)) {
        type = DEFAULT_TYPE;
    }
    if (!node->get_parameter("type_verify", type_verify)) {
        type_verify = DEFAULT_TYPE_VERIFY;
    }

    if (type == "omni")
    {
        core = new TianbotOmni(node);
    }
    else if (type == "ackermann")
    {
        core = new TianbotAckermann(node);
        printf( "new TianbotAckermann(node) success/n");
    }
    else if (type == "diff")
    {
        core = new TianbotDifferential(node);
    }
    else if (type == "rover")
    {
        core = new TianbotRover(node);
    }
    else if (type == "arm")
    {
        // Add arm initialization here
    }

    if (type_verify)
    {
        core->checkDevType();
    }

    // rclcpp::Rate loop_rate(10);
    // while (rclcpp::ok())
    // {
    //     rclcpp::spin_some(node);
    //     loop_rate.sleep();
    // }
    rclcpp::spin(node);

    // 关键：必须在 delete core 之前停掉串口接收线程。
    //
    // 时序问题：delete core 会先跑 ~TianbotAckermann（派生类），
    // 再跑 ~TianbotCore（基类）。派生类析构时 vtable 已经切回基类，
    // 而接收线程此刻若还在跑 boost::bind 绑定的 dataProc（纯虚函数），
    // 就会得到 "pure virtual method called" 并 abort。
    //
    // 在这里显式 close()，对象仍然完整、vtable 仍是派生类，
    // 线程可以安全地跑完最后一次回调再退出。close() 是幂等的，
    // 后面 ~TianbotCore 里的 delete 再调一次也没问题。
    if (core != nullptr && core->comm_inf_ != nullptr)
    {
        core->comm_inf_->close();
    }

    delete core;
    rclcpp::shutdown();
    return 0;
}
