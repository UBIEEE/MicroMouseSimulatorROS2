#pragma once

#include "../core/simulator.hpp"

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int64.hpp>
#include <std_msgs/msg/string.hpp>

#include <memory>
#include <vector>

namespace mms
{

/**
 * Connects the simulator to ROS 2. Topic names are relative, so they can be put in a namespace with
 * --ros-args -r __ns:=/name. See README.md for the list of topics.
 */
class RosBridge final
{
  public:
    static constexpr const char *kNodeName = "micromouse_simulator";

    explicit RosBridge(Simulator &simulator);

    std::shared_ptr<rclcpp::Node> GetNode() const
    {
        return m_node;
    }

  private:
    // (Re)create everything that depends on the configuration: the per-sensor and per-button topics and the timer.
    void ApplyConfig();
    void Publish();

  private:
    Simulator &m_simulator;
    std::shared_ptr<rclcpp::Node> m_node;

    uint64_t m_configGeneration = 0;
    double m_publishRate = 0.0;
    rclcpp::TimerBase::SharedPtr m_publishTimer;

    // Inputs

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr m_cmdVelSubscription;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr m_buzzerSubscription;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr m_setBatteryVoltageSubscription;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr m_resetSubscription;
    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr m_setPoseSubscription;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr m_loadMazeSubscription;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr m_saveMazeSubscription;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr m_loadConfigSubscription;
    std::vector<rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr> m_irEmitterSubscriptions;

    // Outputs

    std::vector<rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr> m_irReadingPublishers;
    std::vector<rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr> m_buttonPublishers;
    rclcpp::Publisher<std_msgs::msg::Int64>::SharedPtr m_leftEncoderPublisher;
    rclcpp::Publisher<std_msgs::msg::Int64>::SharedPtr m_rightEncoderPublisher;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr m_imuPublisher;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr m_batteryVoltagePublisher;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr m_posePublisher;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr m_collidingPublisher;
};

} // namespace mms
