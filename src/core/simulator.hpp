#pragma once

#include "config.hpp"
#include "maze.hpp"

#include <array>
#include <cstdint>
#include <deque>
#include <expected>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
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

    // What the IMU measures, in the robot frame (X forward, Y left, Z up).
    std::array<double, 3> Gyro{};          // rad/s
    std::array<double, 3> Accelerometer{}; // m/s^2, including gravity

    int64_t LeftEncoder = 0, RightEncoder = 0; // ticks

    // Same order as the configured sensors.
    std::vector<float> IRReadings;                     // 0 to 1, 0 when the emitter is off (without errors)
    std::vector<std::optional<double>> IRHitDistances; // mm along the sensor's axis, regardless of the emitter
    std::vector<bool> IREmittersOn;

    std::vector<bool> ButtonsPressed; // Same order as the configured buttons.

    double BatteryVoltage = 0.0; // V
    double BuzzerFrequency = 0.0; // Hz, 0 when off
};

// One of the rays an IR sensor's reading is made from (the emitter's beam, as seen by its receiver).
struct IRBeamRay
{
    double Angle = 0.0;                // rad off the sensor's axis, counter-clockwise
    double Strength = 0.0;             // How much light it carries, relative to the axis (1).
    std::optional<double> HitDistance; // mm from the sensor to the wall it hits, if it's in range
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

    /**
     * The rays of each sensor's beam from where the robot is now, in the order of the configured sensors. A sensor has
     * none if its emitter has been off for a while (kIRBeamPersistence). Robots often turn their emitters on one at a
     * time, so this lets the GUI show all of the beams without flickering.
     */
    std::vector<std::vector<IRBeamRay>> GetIRBeams() const;
    static constexpr double kIRBeamPersistence = 0.1; // s

    // Configuration

    /**
     * Apply a configuration, which resets the IR emitters, buttons, battery voltage and errors. If it names a maze
     * file, that maze is loaded too, otherwise the current maze is kept. Either way, the robot moves to the start.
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

    // Hold a hand in front of the IR sensors that face forward, for the duration (s) from now. It's close enough for a
    // clear reading.
    void WaveHand(double duration);

    // Defaults to the configuration's setting.
    void SetCollisionsEnabled(bool isEnabled);
    bool GetCollisionsEnabled() const;

    // Imperfections of the robot's hardware. Defaults to the configuration's. Setting them restarts the noise from its
    // seed. They must be valid (see Config::Validate()).
    void SetErrors(const ErrorConfig &errors);
    ErrorConfig GetErrors() const;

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
    void SimulateIMUErrors();
    void SimulateVision();
    void SimulateButtons();

    double SampleNoise(double standardDeviation);
    void SetErrorsUnlocked(const ErrorConfig &errors);

    void ApplyConfigUnlocked(const Config &config);
    void SetMazeUnlocked(const Maze &maze);
    void MoveToStartUnlocked();
    void StopUnlocked();
    void BuildIRBeamFan();
    void RebuildWallBoxes();

    bool IsPoseColliding(const Pose &pose) const;
    std::optional<double> CastRay(double originX, double originY, double dirX, double dirY, double maxDistance,
                                  double *cosIncidence) const;
    // The same from an IR sensor, at an angle (rad) off its axis. Also hits the hand, if there is one.
    std::optional<double> CastIRRay(const IRSensorConfig &sensor, double angle, double *cosIncidence) const;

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

    // The same for the forward velocity of the wheels' surface, for their slip.
    std::deque<double> m_wheelVelocityHistory;

    double m_leftWheelRotation = 0.0;  // rad
    double m_rightWheelRotation = 0.0; // rad
    int64_t m_leftEncoder = 0, m_rightEncoder = 0;

    // Errors

    ErrorConfig m_errors;
    ErrorConfig m_activeErrors = ErrorConfig::Ideal(); // m_errors if they're enabled, otherwise ideal.
    std::mt19937 m_random;
    std::normal_distribution<double> m_standardNormal{0.0, 1.0};

    // The IMU's bias and noise for the current step, per axis.
    std::array<double, 3> m_gyroErrors{};          // rad/s
    std::array<double, 3> m_accelerometerErrors{}; // m/s^2

    // Sensors

    std::vector<bool> m_irEmittersOn;
    std::vector<std::optional<double>> m_irLastLitTimes; // s, when each emitter was last on.
    std::vector<float> m_irReadings;
    std::vector<std::optional<double>> m_irHitDistances;

    double m_handEndTime = 0.0; // s, when the hand in front of the sensors goes away.

    std::vector<double> m_irRayAngles; // rad, relative to the sensor's axis
    std::vector<double> m_irRayWeights;

    std::vector<Button> m_buttons;
};

} // namespace mms
