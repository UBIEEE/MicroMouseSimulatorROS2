#pragma once

#include "config.hpp"
#include "maze.hpp"

#include <cstdint>
#include <deque>
#include <expected>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace mms
{

/**
 * Pose of the robot in the world frame: millimeters, origin at the center of the maze's south-west corner post, +X is
 * east and +Y is north. The heading is counter-clockwise from +X, so a heading of pi/2 faces north.
 */
struct Pose
{
    double X = 0.0, Y = 0.0; // mm
    double Heading = 0.0;    // rad, not wrapped
};

// Everything the simulator outputs, at one point in time.
struct SimulatorState
{
    double Time = 0.0; // s, simulated

    Pose RobotPose;
    bool IsColliding = false; // Whether a wall blocked the robot during the last step.

    // Velocities the robot is moving at, and the last ones commanded.
    double LinearVelocity = 0.0, AngularVelocity = 0.0;                   // m/s, rad/s
    double CommandedLinearVelocity = 0.0, CommandedAngularVelocity = 0.0; // m/s, rad/s

    // Accelerometer, in the robot frame (+X forward, +Y left).
    double ForwardAcceleration = 0.0, LeftAcceleration = 0.0; // m/s^2

    int64_t LeftEncoder = 0, RightEncoder = 0; // ticks

    // Same order as the configured sensors.
    std::vector<float> IRReadings;                     // 0 to 1, 0 when the emitter is off
    std::vector<std::optional<double>> IRHitDistances; // mm along the sensor's axis, regardless of the emitter
    std::vector<bool> IREmittersOn;

    std::vector<bool> ButtonsPressed; // Same order as the configured buttons.

    double BatteryVoltage = 0.0; // V
    double BuzzerFrequency = 0.0; // Hz, 0 when off
};

/**
 * Moves a differential drive robot through a maze at commanded velocities (no motor model) and simulates its
 * sensors. All methods are thread-safe.
 */
class Simulator final
{
  public:
    static constexpr double kStepPeriod = 0.001; // s

    explicit Simulator(const Config &config = {});

    // Advance the simulation by kStepPeriod.
    void Step();

    SimulatorState GetState() const;

    // Configuration

    /**
     * Apply a configuration, which resets the IR emitters, buttons and battery voltage. If it names a maze file, that
     * maze is loaded too, otherwise the current maze is kept. Either way, the robot moves to the start.
     * Nothing changes if the maze file can't be loaded.
     */
    std::expected<void, std::string> SetConfig(const Config &config);
    std::expected<void, std::string> LoadConfig(const std::filesystem::path &path);

    std::shared_ptr<const Config> GetConfig() const;
    // Changes every time a configuration is applied.
    uint64_t GetConfigGeneration() const;

    // Maze

    // Loading or setting a maze moves the robot to the start. Nothing changes if the file can't be loaded.
    std::expected<void, std::string> LoadMaze(const std::filesystem::path &path);
    std::expected<void, std::string> SaveMaze(const std::filesystem::path &path) const;
    void SetMaze(const Maze &maze);
    Maze GetMaze() const;
    void SetMazeWall(Cell cell, Direction direction, bool isPresent);

    // Inputs

    void SetVelocityCommand(double linearVelocity, double angularVelocity); // m/s, rad/s
    void SetIREmitterOn(size_t sensorIndex, bool isOn);
    void SetBuzzerFrequency(double frequency); // Hz, 0 for off
    void SetBatteryVoltage(double voltage);

    // Hold the button down for the duration (s). Pressing a button that's already down extends the press.
    void PressButton(size_t buttonIndex, double duration);

    // Defaults to the configuration's setting.
    void SetCollisionsEnabled(bool isEnabled);
    bool GetCollisionsEnabled() const;

    // Both of these stop the robot and clear the velocity command.
    void SetPose(const Pose &pose);
    // In the start cell, facing its opening, with its back flush against the wall behind it.
    void MoveToStart();

  private:
    struct Box
    {
        double MinX, MinY, MaxX, MaxY;
    };

    struct Button
    {
        bool IsPressed = false;
        double ReleaseTime = 0.0; // s
    };

    double GetTimeUnlocked() const
    {
        return static_cast<double>(m_steps) * kStepPeriod;
    }

    void SimulateMovement();
    void SimulateVision();
    void SimulateButtons();

    void ApplyConfigUnlocked(const Config &config);
    void SetMazeUnlocked(const Maze &maze);
    void MoveToStartUnlocked();
    void StopUnlocked();
    void BuildIRBeamFan();
    void RebuildWallBoxes();

    bool IsPoseColliding(const Pose &pose) const;
    std::optional<double> CastRay(double originX, double originY, double dirX, double dirY, double maxDistance,
                                  double *cosIncidence) const;

  private:
    mutable std::mutex m_mutex;

    uint64_t m_steps = 0;

    std::shared_ptr<const Config> m_config;
    uint64_t m_configGeneration = 0;
    bool m_areCollisionsEnabled = true;

    Maze m_maze;
    std::vector<Box> m_wallBoxes; // Walls and posts of m_maze, in world coordinates.

    // Inputs

    double m_commandedLinearVelocity = 0.0;  // m/s
    double m_commandedAngularVelocity = 0.0; // rad/s
    double m_lastCommandTime = 0.0;          // s

    double m_batteryVoltage = 0.0;
    double m_buzzerFrequency = 0.0;

    // Motion (doubles in SI units or mm, to avoid accumulating float error)

    Pose m_pose;
    double m_linearVelocity = 0.0;  // m/s
    double m_angularVelocity = 0.0; // rad/s
    bool m_isColliding = false;

    // The accelerometer measures the change in velocity over a short window, instead of over one step, so that
    // velocity commands (which change the velocity instantly) don't make huge spikes.
    std::deque<double> m_linearVelocityHistory;
    double m_forwardAcceleration = 0.0; // m/s^2

    double m_leftWheelRotation = 0.0;  // rad
    double m_rightWheelRotation = 0.0; // rad
    int64_t m_leftEncoder = 0, m_rightEncoder = 0;

    // Sensors

    std::vector<bool> m_irEmittersOn;
    std::vector<float> m_irReadings;
    std::vector<std::optional<double>> m_irHitDistances;

    std::vector<double> m_irRayAngles; // rad, relative to the sensor's axis
    std::vector<double> m_irRayWeights;

    std::vector<Button> m_buttons;
};

} // namespace mms
