#pragma once

#include <expected>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

namespace mms
{

// Lengths are in millimeters and angles in degrees. Points on the robot use the ROS convention (REP 103): the origin is
// the robot's center of rotation, +X is forward and +Y is to the left. Angles are counter-clockwise from forward.

struct Point
{
    double X = 0.0, Y = 0.0;

    bool operator==(const Point &) const = default;
};

struct IRSensorConfig
{
    std::string Name;
    Point Position;
    double Angle = 0.0;

    bool operator==(const IRSensorConfig &) const = default;
};

struct IRConfig
{
    // Readings are the normalized reflected intensity, falling off with the square of the distance: 1 at or closer
    // than the saturation distance, and 0 beyond the max range.
    double SaturationDistance = 30.0;
    double MaxRange = 150.0;

    // Angles off-axis at which the emitter's output, or the receiver's sensitivity, drops to 50%. Both are modeled as
    // cos^m patterns. 0 reduces the beam to a single exact ray.
    double EmitterHalfAngle = 5.0;
    double ReceiverHalfAngle = 30.0;

    std::vector<IRSensorConfig> Sensors = {
        {.Name = "front_left", .Position = {24.4506, 30.1236}, .Angle = 7.0},
        {.Name = "side_left", .Position = {39.6711, -13.3672}, .Angle = 54.0},
        {.Name = "side_right", .Position = {39.6711, 13.3672}, .Angle = -54.0},
        {.Name = "front_right", .Position = {24.4506, -30.1236}, .Angle = -7.0},
    };

    bool operator==(const IRConfig &) const = default;
};

struct RobotConfig
{
    // Used for collisions and drawing, in order around the robot (either direction).
    std::vector<Point> Outline = {
        {-30.0, -35.0}, {33.0, -35.0}, {46.75, -15.25}, {46.75, 15.25}, {33.0, 35.0}, {-30.0, 35.0},
    };

    double TrackWidth = 62.0;
    double WheelDiameter = 23.5;
    int EncoderResolution = 1024; // Ticks per wheel revolution.

    double BatteryVoltage = 8.4; // V

    std::vector<std::string> Buttons = {"a", "b", "c", "d"};

    IRConfig IR;

    // Distance from the center of rotation to the back of the outline.
    double GetCenterToBack() const;

    bool operator==(const RobotConfig &) const = default;
};

struct MazeConfig
{
    double CellWidth = 180.0; // Distance between the centers of neighboring posts.
    double WallThickness = 12.0;

    bool operator==(const MazeConfig &) const = default;
};

struct SimulationConfig
{
    double PublishRate = 200.0; // Hz, for all sensor topics.
    bool Collisions = true;     // Whether walls stop the robot.
    double CmdVelTimeout = 0.0; // s, stop the robot if no velocity command arrives for this long. 0 disables.

    bool operator==(const SimulationConfig &) const = default;
};

// Loaded from a YAML file, see config/example.yaml. The defaults are those of the robot this simulator was first made
// for.
struct Config
{
    std::filesystem::path MazeFile; // Empty for the default maze.
    MazeConfig Maze;
    RobotConfig Robot;
    SimulationConfig Simulation;

    bool operator==(const Config &) const = default;

    // Returns an error message, or an empty string if the configuration is valid.
    std::string Validate() const;
};

// Relative maze file paths are resolved against baseDirectory.
std::expected<Config, std::string> ParseConfig(std::string_view yaml, const std::filesystem::path &baseDirectory);
// Relative maze file paths are resolved against the config file's directory.
std::expected<Config, std::string> LoadConfigFile(const std::filesystem::path &path);

} // namespace mms
