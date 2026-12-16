#include "config.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <format>
#include <fstream>
#include <initializer_list>
#include <numbers>
#include <set>
#include <sstream>
#include <stdexcept>

namespace mms
{

bool IRSensorConfig::FacesForward() const
{
    // The angle might not be wrapped.
    return std::cos(Angle * std::numbers::pi / 180.0) > std::numbers::sqrt2 / 2.0;
}

double RobotConfig::GetCenterToBack() const
{
    double minX = 0.0;
    for (const Point &point : Outline)
    {
        minX = std::min(minX, point.X);
    }
    return -minX;
}

ErrorConfig ErrorConfig::Ideal()
{
    return ErrorConfig{
        .GyroBias = {},
        .GyroNoise = 0.0,
        .GyroScale = 1.0,
        .AccelerometerBias = {},
        .AccelerometerNoise = 0.0,
        .LeftWheelDiameterScale = 1.0,
        .RightWheelDiameterScale = 1.0,
        .TrackWidthScale = 1.0,
        .SlipPerAcceleration = 0.0,
        .IRGain = {},
        .IRAmbient = 0.0,
        .IRNoise = 0.0,
    };
}

//
// Validation
//

// Names are used in topic names, so they must be valid ROS name tokens.
static bool IsValidName(const std::string &name)
{
    if (name.empty() || !std::isalpha(static_cast<unsigned char>(name[0])) || name.find("__") != std::string::npos)
    {
        return false;
    }
    return std::ranges::all_of(name, [](char c) { return std::isalnum(static_cast<unsigned char>(c)) || c == '_'; });
}

static std::string ValidateNames(const std::vector<std::string> &names, std::string_view what)
{
    std::set<std::string> seen;
    for (const std::string &name : names)
    {
        if (!IsValidName(name))
        {
            return std::format("Invalid {} name \"{}\": names must start with a letter, and only contain letters, "
                               "digits and single underscores",
                               what, name);
        }
        if (!seen.insert(name).second)
        {
            return std::format("There is more than one {} named \"{}\"", what, name);
        }
    }
    return {};
}

std::string Config::Validate() const
{
    if (!(Maze.CellWidth > 0.0) || !(Maze.WallThickness > 0.0) || !(Maze.WallThickness < Maze.CellWidth))
    {
        return "maze: cell_width and wall_thickness must be positive, and the walls thinner than the cells";
    }

    if (Robot.Outline.size() < 3)
    {
        return "robot.outline: needs at least 3 points";
    }
    if (!(Robot.TrackWidth > 0.0) || !(Robot.WheelDiameter > 0.0) || !(Robot.EncoderResolution > 0.0))
    {
        return "robot: track_width, wheel_diameter and encoder_resolution must be positive";
    }
    if (!(Robot.BatteryVoltage >= 0.0))
    {
        return "robot.battery_voltage: can't be negative";
    }

    const IRConfig &ir = Robot.IR;
    if (!(ir.SaturationDistance > 0.0) || !(ir.MaxRange > ir.SaturationDistance))
    {
        return "robot.ir: saturation_distance must be positive, and max_range greater than it";
    }
    auto IsValidHalfAngle = [](double angle) { return angle >= 0.0 && angle < 90.0; };
    if (!IsValidHalfAngle(ir.EmitterHalfAngle) || !IsValidHalfAngle(ir.ReceiverHalfAngle))
    {
        return "robot.ir: emitter_half_angle and receiver_half_angle must be from 0 to less than 90 degrees";
    }

    std::vector<std::string> sensorNames;
    for (const IRSensorConfig &sensor : ir.Sensors)
    {
        sensorNames.push_back(sensor.Name);
    }
    if (std::string error = ValidateNames(sensorNames, "IR sensor"); !error.empty())
    {
        return "robot.ir.sensors: " + error;
    }
    if (std::string error = ValidateNames(Robot.Buttons, "button"); !error.empty())
    {
        return "robot.buttons: " + error;
    }

    if (!(Simulation.PublishRate > 0.0 && Simulation.PublishRate <= 1000.0))
    {
        return "simulation.publish_rate: must be more than 0 and at most 1000 Hz";
    }
    if (!(Simulation.CmdVelTimeout >= 0.0))
    {
        return "simulation.cmd_vel_timeout: can't be negative";
    }

    if (Errors.Seed < 0)
    {
        return "errors.seed: can't be negative";
    }
    if (!(Errors.GyroScale > 0.0) || !(Errors.LeftWheelDiameterScale > 0.0) ||
        !(Errors.RightWheelDiameterScale > 0.0) || !(Errors.TrackWidthScale > 0.0))
    {
        return "errors: gyro_scale, left_wheel_diameter_scale, right_wheel_diameter_scale and track_width_scale must "
               "be positive";
    }
    if (!(Errors.GyroNoise >= 0.0) || !(Errors.AccelerometerNoise >= 0.0) || !(Errors.IRNoise >= 0.0) ||
        !(Errors.IRAmbient >= 0.0) || !(Errors.SlipPerAcceleration >= 0.0))
    {
        return "errors: gyro_noise, accelerometer_noise, ir_noise, ir_ambient and slip_per_acceleration can't be "
               "negative";
    }
    if (std::ranges::any_of(Errors.IRGain, [](double gain) { return !(gain >= 0.0); }))
    {
        return "errors.ir_gain: can't be negative";
    }

    return {};
}

//
// Parsing
//

namespace
{

struct ConfigError : std::runtime_error
{
    using std::runtime_error::runtime_error;
};

std::string Where(const YAML::Node &node)
{
    const YAML::Mark mark = node.Mark();
    return mark.is_null() ? std::string() : std::format("line {}: ", mark.line + 1);
}

std::string Join(std::string_view path, std::string_view key)
{
    return path.empty() ? std::string(key) : std::format("{}.{}", path, key);
}

void ExpectMap(const YAML::Node &node, std::string_view path)
{
    if (!node.IsMap())
    {
        throw ConfigError(std::format("{}{}: expected a map", Where(node), path.empty() ? "file" : path));
    }
}

void ExpectSequence(const YAML::Node &node, std::string_view path)
{
    if (!node.IsSequence())
    {
        throw ConfigError(std::format("{}{}: expected a list", Where(node), path));
    }
}

// Catch misspelled keys, which would otherwise be silently ignored.
void CheckKeys(const YAML::Node &map, std::string_view path, std::initializer_list<std::string_view> keys)
{
    for (const auto &item : map)
    {
        const std::string key = item.first.as<std::string>();
        if (std::ranges::find(keys, key) == keys.end())
        {
            throw ConfigError(std::format("{}unknown setting {}", Where(item.first), Join(path, key)));
        }
    }
}

template <typename T> constexpr const char *kTypeName = "a value";
template <> constexpr const char *kTypeName<double> = "a number";
template <> constexpr const char *kTypeName<int> = "an integer";
template <> constexpr const char *kTypeName<bool> = "true or false";
template <> constexpr const char *kTypeName<std::string> = "a string";

template <typename T> T As(const YAML::Node &node, std::string_view path)
{
    try
    {
        if (!node.IsScalar())
        {
            throw YAML::Exception(node.Mark(), "not a scalar");
        }
        T value = node.as<T>();
        if constexpr (std::is_same_v<T, double>)
        {
            if (!std::isfinite(value))
            {
                throw YAML::Exception(node.Mark(), "not finite");
            }
        }
        return value;
    }
    catch (const YAML::Exception &)
    {
        throw ConfigError(std::format("{}{}: expected {}", Where(node), path, kTypeName<T>));
    }
}

// Leaves value unchanged if the key isn't there.
template <typename T> void Read(const YAML::Node &map, std::string_view key, std::string_view path, T &value)
{
    if (const YAML::Node node = map[std::string(key)])
    {
        value = As<T>(node, Join(path, key));
    }
}

Point ReadPoint(const YAML::Node &node, std::string_view path)
{
    if (!node.IsSequence() || node.size() != 2)
    {
        throw ConfigError(std::format("{}{}: expected a point like [x, y]", Where(node), path));
    }
    return Point{As<double>(node[0], path), As<double>(node[1], path)};
}

void ReadAxes(const YAML::Node &map, std::string_view key, std::string_view path, std::array<double, 3> &axes)
{
    if (const YAML::Node node = map[std::string(key)])
    {
        const std::string axesPath = Join(path, key);
        if (!node.IsSequence() || node.size() != axes.size())
        {
            throw ConfigError(std::format("{}{}: expected a value per axis, like [x, y, z]", Where(node), axesPath));
        }
        for (size_t i = 0; i < axes.size(); i++)
        {
            axes[i] = As<double>(node[i], axesPath);
        }
    }
}

void ReadErrors(const YAML::Node &map, std::string_view path, ErrorConfig &errors)
{
    ExpectMap(map, path);
    CheckKeys(map, path,
              {"enabled", "seed", "gyro_bias", "gyro_noise", "gyro_scale", "accelerometer_bias", "accelerometer_noise",
               "left_wheel_diameter_scale", "right_wheel_diameter_scale", "track_width_scale", "slip_per_acceleration",
               "ir_gain", "ir_ambient", "ir_noise"});

    Read(map, "enabled", path, errors.Enabled);
    Read(map, "seed", path, errors.Seed);

    ReadAxes(map, "gyro_bias", path, errors.GyroBias);
    Read(map, "gyro_noise", path, errors.GyroNoise);
    Read(map, "gyro_scale", path, errors.GyroScale);
    ReadAxes(map, "accelerometer_bias", path, errors.AccelerometerBias);
    Read(map, "accelerometer_noise", path, errors.AccelerometerNoise);

    Read(map, "left_wheel_diameter_scale", path, errors.LeftWheelDiameterScale);
    Read(map, "right_wheel_diameter_scale", path, errors.RightWheelDiameterScale);
    Read(map, "track_width_scale", path, errors.TrackWidthScale);
    Read(map, "slip_per_acceleration", path, errors.SlipPerAcceleration);

    if (const YAML::Node gains = map["ir_gain"])
    {
        const std::string gainsPath = Join(path, "ir_gain");
        ExpectSequence(gains, gainsPath);

        errors.IRGain.clear();
        for (const YAML::Node &gain : gains)
        {
            errors.IRGain.push_back(As<double>(gain, gainsPath));
        }
    }
    Read(map, "ir_ambient", path, errors.IRAmbient);
    Read(map, "ir_noise", path, errors.IRNoise);
}

void ReadIR(const YAML::Node &map, std::string_view path, IRConfig &ir)
{
    ExpectMap(map, path);
    CheckKeys(map, path,
              {"saturation_distance", "max_range", "emitter_half_angle", "receiver_half_angle", "sensors"});

    Read(map, "saturation_distance", path, ir.SaturationDistance);
    Read(map, "max_range", path, ir.MaxRange);
    Read(map, "emitter_half_angle", path, ir.EmitterHalfAngle);
    Read(map, "receiver_half_angle", path, ir.ReceiverHalfAngle);

    if (const YAML::Node sensors = map["sensors"])
    {
        const std::string sensorsPath = Join(path, "sensors");
        ExpectSequence(sensors, sensorsPath);

        ir.Sensors.clear();
        for (const YAML::Node &node : sensors)
        {
            ExpectMap(node, sensorsPath);
            CheckKeys(node, sensorsPath, {"name", "x", "y", "angle"});

            IRSensorConfig sensor;
            for (const char *key : {"name", "x", "y"})
            {
                if (!node[key])
                {
                    throw ConfigError(std::format("{}{}: every sensor needs a {}", Where(node), sensorsPath, key));
                }
            }
            Read(node, "name", sensorsPath, sensor.Name);
            Read(node, "x", sensorsPath, sensor.Position.X);
            Read(node, "y", sensorsPath, sensor.Position.Y);
            Read(node, "angle", sensorsPath, sensor.Angle);
            ir.Sensors.push_back(std::move(sensor));
        }
    }
}

void ReadRobot(const YAML::Node &map, std::string_view path, RobotConfig &robot)
{
    ExpectMap(map, path);
    CheckKeys(map, path,
              {"outline", "track_width", "wheel_diameter", "encoder_resolution", "battery_voltage", "buttons", "ir"});

    if (const YAML::Node outline = map["outline"])
    {
        const std::string outlinePath = Join(path, "outline");
        ExpectSequence(outline, outlinePath);

        robot.Outline.clear();
        for (const YAML::Node &point : outline)
        {
            robot.Outline.push_back(ReadPoint(point, outlinePath));
        }
    }

    Read(map, "track_width", path, robot.TrackWidth);
    Read(map, "wheel_diameter", path, robot.WheelDiameter);
    Read(map, "encoder_resolution", path, robot.EncoderResolution);
    Read(map, "battery_voltage", path, robot.BatteryVoltage);

    if (const YAML::Node buttons = map["buttons"])
    {
        const std::string buttonsPath = Join(path, "buttons");
        ExpectSequence(buttons, buttonsPath);

        robot.Buttons.clear();
        for (const YAML::Node &button : buttons)
        {
            robot.Buttons.push_back(As<std::string>(button, buttonsPath));
        }
    }

    if (const YAML::Node ir = map["ir"])
    {
        ReadIR(ir, Join(path, "ir"), robot.IR);
    }
}

Config ReadConfig(const YAML::Node &root, const std::filesystem::path &baseDirectory)
{
    Config config;
    if (root.IsNull()) // Empty file
    {
        return config;
    }

    ExpectMap(root, "");
    CheckKeys(root, "", {"maze_file", "maze", "robot", "simulation", "errors"});

    if (const YAML::Node mazeFile = root["maze_file"])
    {
        const std::filesystem::path path = As<std::string>(mazeFile, "maze_file");
        config.MazeFile = path.empty() || path.is_absolute() ? path : (baseDirectory / path).lexically_normal();
    }

    if (const YAML::Node maze = root["maze"])
    {
        ExpectMap(maze, "maze");
        CheckKeys(maze, "maze", {"cell_width", "wall_thickness"});
        Read(maze, "cell_width", "maze", config.Maze.CellWidth);
        Read(maze, "wall_thickness", "maze", config.Maze.WallThickness);
    }

    if (const YAML::Node robot = root["robot"])
    {
        ReadRobot(robot, "robot", config.Robot);
    }

    if (const YAML::Node simulation = root["simulation"])
    {
        ExpectMap(simulation, "simulation");
        CheckKeys(simulation, "simulation", {"publish_rate", "collisions", "cmd_vel_timeout"});
        Read(simulation, "publish_rate", "simulation", config.Simulation.PublishRate);
        Read(simulation, "collisions", "simulation", config.Simulation.Collisions);
        Read(simulation, "cmd_vel_timeout", "simulation", config.Simulation.CmdVelTimeout);
    }

    if (const YAML::Node errors = root["errors"])
    {
        ReadErrors(errors, "errors", config.Errors);
    }

    return config;
}

} // namespace

std::expected<Config, std::string> ParseConfig(std::string_view yaml, const std::filesystem::path &baseDirectory)
{
    Config config;
    try
    {
        config = ReadConfig(YAML::Load(std::string(yaml)), baseDirectory);
    }
    catch (const ConfigError &error)
    {
        return std::unexpected(error.what());
    }
    catch (const YAML::Exception &error)
    {
        return std::unexpected(std::format("line {}: {}", error.mark.line + 1, error.msg));
    }

    if (std::string error = config.Validate(); !error.empty())
    {
        return std::unexpected(std::move(error));
    }
    return config;
}

std::expected<Config, std::string> LoadConfigFile(const std::filesystem::path &path)
{
    std::ifstream file(path);
    if (!file)
    {
        return std::unexpected(std::format("{}: Can't open the file", path.string()));
    }

    std::ostringstream text;
    text << file.rdbuf();

    std::expected<Config, std::string> config = ParseConfig(text.str(), std::filesystem::absolute(path).parent_path());
    if (!config)
    {
        return std::unexpected(std::format("{}: {}", path.string(), config.error()));
    }
    return config;
}

} // namespace mms
