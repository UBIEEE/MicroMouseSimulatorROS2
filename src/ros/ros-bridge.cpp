#include "ros-bridge.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>

namespace mms
{

static constexpr size_t kQueueDepth = 10;

static constexpr const char *kRobotFrame = "base_link";
static constexpr const char *kMazeFrame = "maze";

RosBridge::RosBridge(Simulator &simulator)
    : m_simulator(simulator), m_node(std::make_shared<rclcpp::Node>(kNodeName))
{
    using namespace geometry_msgs::msg;
    using namespace std_msgs::msg;

    m_cmdVelSubscription = m_node->create_subscription<Twist>(
        "cmd_vel", kQueueDepth,
        [this](const Twist &message) { m_simulator.SetVelocityCommand(message.linear.x, message.angular.z); });

    m_buzzerSubscription = m_node->create_subscription<Float32>(
        "buzzer", kQueueDepth, [this](const Float32 &message) { m_simulator.SetBuzzerFrequency(message.data); });

    m_setBatteryVoltageSubscription = m_node->create_subscription<Float32>(
        "set_battery_voltage", kQueueDepth,
        [this](const Float32 &message) { m_simulator.SetBatteryVoltage(message.data); });

    m_resetSubscription = m_node->create_subscription<Empty>(
        "reset", kQueueDepth, [this](const Empty &) { m_simulator.MoveToStart(); });

    m_setPoseSubscription = m_node->create_subscription<geometry_msgs::msg::Pose>(
        "set_pose", kQueueDepth, [this](const geometry_msgs::msg::Pose &message) {
            const auto &q = message.orientation;
            const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
            m_simulator.SetPose(mms::Pose{
                .X = message.position.x * 1000.0,
                .Y = message.position.y * 1000.0,
                .Heading = yaw,
            });
        });

    m_loadMazeSubscription =
        m_node->create_subscription<String>("load_maze", kQueueDepth, [this](const String &message) {
            if (auto result = m_simulator.LoadMaze(message.data); !result)
            {
                RCLCPP_ERROR(m_node->get_logger(), "Failed to load maze: %s", result.error().c_str());
                return;
            }
            RCLCPP_INFO(m_node->get_logger(), "Loaded maze %s", message.data.c_str());
        });

    m_saveMazeSubscription =
        m_node->create_subscription<String>("save_maze", kQueueDepth, [this](const String &message) {
            if (auto result = m_simulator.SaveMaze(message.data); !result)
            {
                RCLCPP_ERROR(m_node->get_logger(), "Failed to save maze: %s", result.error().c_str());
                return;
            }
            RCLCPP_INFO(m_node->get_logger(), "Saved maze to %s", message.data.c_str());
        });

    m_loadConfigSubscription =
        m_node->create_subscription<String>("load_config", kQueueDepth, [this](const String &message) {
            if (auto result = m_simulator.LoadConfig(message.data); !result)
            {
                RCLCPP_ERROR(m_node->get_logger(), "Failed to load configuration: %s", result.error().c_str());
                return;
            }
            RCLCPP_INFO(m_node->get_logger(), "Loaded configuration %s", message.data.c_str());
            ApplyConfig();
        });

    m_leftEncoderPublisher = m_node->create_publisher<Int64>("encoders/left", kQueueDepth);
    m_rightEncoderPublisher = m_node->create_publisher<Int64>("encoders/right", kQueueDepth);
    m_imuPublisher = m_node->create_publisher<sensor_msgs::msg::Imu>("imu", kQueueDepth);
    m_batteryVoltagePublisher = m_node->create_publisher<Float32>("battery/voltage", kQueueDepth);
    m_posePublisher = m_node->create_publisher<PoseStamped>("ground_truth/pose", kQueueDepth);
    m_collidingPublisher = m_node->create_publisher<Bool>("ground_truth/colliding", kQueueDepth);

    ApplyConfig();
}

void RosBridge::ApplyConfig()
{
    using namespace std_msgs::msg;

    const uint64_t generation = m_simulator.GetConfigGeneration();
    if (generation == m_configGeneration)
    {
        return;
    }
    m_configGeneration = generation;

    const std::shared_ptr<const Config> config = m_simulator.GetConfig();

    m_irEmitterSubscriptions.clear();
    m_irReadingPublishers.clear();
    for (size_t i = 0; i < config->Robot.IR.Sensors.size(); i++)
    {
        const std::string prefix = std::format("ir/{}/", config->Robot.IR.Sensors[i].Name);

        m_irReadingPublishers.push_back(m_node->create_publisher<Float32>(prefix + "reading", kQueueDepth));
        m_irEmitterSubscriptions.push_back(m_node->create_subscription<Bool>(
            prefix + "emitter", kQueueDepth, [this, i](const Bool &message) {
                m_simulator.SetIREmitterOn(i, message.data);
            }));
    }

    m_buttonPublishers.clear();
    for (const std::string &button : config->Robot.Buttons)
    {
        m_buttonPublishers.push_back(m_node->create_publisher<Bool>("buttons/" + button, kQueueDepth));
    }

    if (config->Simulation.PublishRate != m_publishRate)
    {
        m_publishRate = config->Simulation.PublishRate;
        m_publishTimer = m_node->create_wall_timer(std::chrono::duration<double>(1.0 / m_publishRate),
                                                   [this] { Publish(); });
    }
}

void RosBridge::Publish()
{
    // The configuration can also change from the GUI.
    ApplyConfig();

    const SimulatorState state = m_simulator.GetState();
    const rclcpp::Time now = m_node->now();

    // The state and the publishers can be from different configurations for a moment, if one was applied just now.
    for (size_t i = 0; i < std::min(state.IRReadings.size(), m_irReadingPublishers.size()); i++)
    {
        std_msgs::msg::Float32 message;
        message.data = state.IRReadings[i];
        m_irReadingPublishers[i]->publish(message);
    }

    for (size_t i = 0; i < std::min(state.ButtonsPressed.size(), m_buttonPublishers.size()); i++)
    {
        std_msgs::msg::Bool message;
        message.data = state.ButtonsPressed[i];
        m_buttonPublishers[i]->publish(message);
    }

    {
        std_msgs::msg::Int64 message;
        message.data = state.LeftEncoder;
        m_leftEncoderPublisher->publish(message);
        message.data = state.RightEncoder;
        m_rightEncoderPublisher->publish(message);
    }

    {
        sensor_msgs::msg::Imu message;
        message.header.stamp = now;
        message.header.frame_id = kRobotFrame;
        message.orientation_covariance[0] = -1.0; // No orientation estimate
        message.angular_velocity.x = state.Gyro[0];
        message.angular_velocity.y = state.Gyro[1];
        message.angular_velocity.z = state.Gyro[2];
        message.linear_acceleration.x = state.Accelerometer[0];
        message.linear_acceleration.y = state.Accelerometer[1];
        message.linear_acceleration.z = state.Accelerometer[2];
        m_imuPublisher->publish(message);
    }

    {
        std_msgs::msg::Float32 message;
        message.data = static_cast<float>(state.BatteryVoltage);
        m_batteryVoltagePublisher->publish(message);
    }

    {
        geometry_msgs::msg::PoseStamped message;
        message.header.stamp = now;
        message.header.frame_id = kMazeFrame;
        message.pose.position.x = state.RobotPose.X / 1000.0;
        message.pose.position.y = state.RobotPose.Y / 1000.0;
        message.pose.orientation.z = std::sin(state.RobotPose.Heading / 2.0);
        message.pose.orientation.w = std::cos(state.RobotPose.Heading / 2.0);
        m_posePublisher->publish(message);
    }

    {
        std_msgs::msg::Bool message;
        message.data = state.IsColliding;
        m_collidingPublisher->publish(message);
    }
}

} // namespace mms
