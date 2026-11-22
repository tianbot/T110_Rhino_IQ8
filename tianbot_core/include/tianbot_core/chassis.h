#ifndef __CHASIS_H__
#define __CHASIS_H__

#include <rclcpp/rclcpp.hpp>
#include "serial.h"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include <tf2/LinearMath/Quaternion.h>
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/float32.hpp"
#include "core.h"

#ifdef BUILD_BEFORE_HUMBLE
    #include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#else
    #include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#endif

#define DEFAULT_BASE_FRAME "base_link"
#define DEFAULT_ODOM_FRAME "odom"
#define DEFAULT_IMU_FRAME "imu_link"

// 本车所有路径都由 EKF (robot_localization) 发布 odom->base_link，
// 底盘节点不应重复发布。默认改 false，避免直接 ros2 run 时与 EKF 抢 TF。
#define DEFAULT_PUBLISH_TF false

using namespace std;

class TianbotChasis : public TianbotCore {
public:
    TianbotChasis(const std::shared_ptr<rclcpp::Node> & node);

private:
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Pose2D>::SharedPtr uwb_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr voltage_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Clock::SharedPtr clock_;
    geometry_msgs::msg::TransformStamped odom_tf_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    // in-class 默认值：publish_tf_ 目前依赖 get_parameter 赋值，
    // 参数未声明时 Jazzy 会抛异常而不是返回 false，那时构造函数已经中断，
    // 给默认值是防止将来改用其他读取方式后读到栈上的未定义值
    bool publish_tf_{DEFAULT_PUBLISH_TF};
    std::string base_frame_{DEFAULT_BASE_FRAME};
    std::string odom_frame_{DEFAULT_ODOM_FRAME};
    std::string imu_frame_{DEFAULT_IMU_FRAME};
    bool publisher_init_done{false};
    virtual void tianbotDataProc(unsigned char *buf, int len);
};

inline geometry_msgs::msg::Quaternion createQuaternionMsgFromYaw(double yaw)
{
    tf2::Quaternion q;
    q.setRPY(0, 0, yaw);
    return tf2::toMsg(q);
}

inline geometry_msgs::msg::Quaternion createQuaternionMsgFromRollPitchYaw(double roll, double pitch, double yaw)
{
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    return tf2::toMsg(q);
}

#endif
