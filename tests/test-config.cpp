#include "core/config.hpp"

#include <gtest/gtest.h>

using namespace mms;

static std::expected<Config, std::string> Parse(std::string_view yaml)
{
    return ParseConfig(yaml, "/base");
}

TEST(Config, DefaultsAreValid)
{
    EXPECT_EQ(Config().Validate(), "");
}

TEST(Config, ExampleMatchesDefaults)
{
    const std::expected<Config, std::string> config = LoadConfigFile(MMS_EXAMPLE_CONFIG_PATH);
    ASSERT_TRUE(config) << config.error();
    EXPECT_EQ(*config, Config());
}

TEST(Config, EmptyIsDefault)
{
    const std::expected<Config, std::string> config = Parse("");
    ASSERT_TRUE(config) << config.error();
    EXPECT_EQ(*config, Config());
}

TEST(Config, PartialOverride)
{
    const std::expected<Config, std::string> config = Parse(R"(
maze_file: mazes/test.txt
maze:
  cell_width: 90
robot:
  encoder_resolution: 117.257
  buttons: [start]
  ir:
    max_range: 200
    sensors:
      - {name: front, x: 40, y: 0}
)");
    ASSERT_TRUE(config) << config.error();

    EXPECT_EQ(config->MazeFile, std::filesystem::path("/base/mazes/test.txt"));
    EXPECT_EQ(config->Maze.CellWidth, 90.0);
    EXPECT_EQ(config->Maze.WallThickness, Config().Maze.WallThickness);
    EXPECT_EQ(config->Robot.EncoderResolution, 117.257);
    EXPECT_EQ(config->Robot.Buttons, std::vector<std::string>{"start"});
    EXPECT_EQ(config->Robot.IR.MaxRange, 200.0);
    ASSERT_EQ(config->Robot.IR.Sensors.size(), 1u);
    EXPECT_EQ(config->Robot.IR.Sensors[0], (IRSensorConfig{.Name = "front", .Position = {40.0, 0.0}, .Angle = 0.0}));
    EXPECT_EQ(config->Robot.Outline, Config().Robot.Outline);
}

TEST(Config, AbsoluteMazeFile)
{
    const std::expected<Config, std::string> config = Parse("maze_file: /mazes/test.txt");
    ASSERT_TRUE(config) << config.error();
    EXPECT_EQ(config->MazeFile, std::filesystem::path("/mazes/test.txt"));
}

TEST(Config, HardwareErrors)
{
    EXPECT_FALSE(Config().Errors.Enabled);

    const std::expected<Config, std::string> config = Parse(R"(
errors:
  enabled: true
  seed: 7
  gyro_bias: [1, 2, -3]
  track_width_scale: 1.1
  ir_gain: [0.5, 2]
)");
    ASSERT_TRUE(config) << config.error();

    ErrorConfig expected; // The rest keep their (realistic) defaults.
    expected.Enabled = true;
    expected.Seed = 7;
    expected.GyroBias = {1.0, 2.0, -3.0};
    expected.TrackWidthScale = 1.1;
    expected.IRGain = {0.5, 2.0};
    EXPECT_EQ(config->Errors, expected);

    // The gains repeat if there are more sensors.
    EXPECT_EQ(config->Errors.GetIRGain(1), 2.0);
    EXPECT_EQ(config->Errors.GetIRGain(2), 0.5);
}

TEST(Config, Errors)
{
    auto ExpectError = [](std::string_view yaml, std::string_view expectedError) {
        const std::expected<Config, std::string> config = Parse(yaml);
        ASSERT_FALSE(config) << yaml;
        EXPECT_NE(config.error().find(expectedError), std::string::npos) << config.error();
    };

    ExpectError("robot:\n  track_widht: 50", "line 2: unknown setting robot.track_widht");
    ExpectError("robot:\n  track_width: wide", "line 2: robot.track_width: expected a number");
    ExpectError("robot:\n  track_width: -5", "track_width");
    ExpectError("robot:\n  encoder_resolution: 0", "encoder_resolution");
    ExpectError("robot:\n  outline: [[0, 0], [1, 1]]", "at least 3 points");
    ExpectError("robot:\n  outline: [[0, 0, 0]]", "expected a point");
    ExpectError("robot:\n  buttons: [a, a]", "more than one button named \"a\"");
    ExpectError("robot:\n  buttons: [\"1st\"]", "Invalid button name");
    ExpectError("robot:\n  ir:\n    sensors:\n      - {x: 1, y: 2}", "every sensor needs a name");
    ExpectError("robot:\n  ir:\n    max_range: 10", "max_range");
    ExpectError("simulation:\n  publish_rate: 5000", "publish_rate");
    ExpectError("errors:\n  gyro_bais: 1", "line 2: unknown setting errors.gyro_bais");
    ExpectError("errors:\n  gyro_bias: 1", "line 2: errors.gyro_bias: expected a value per axis");
    ExpectError("errors:\n  gyro_bias: [1, 2]", "expected a value per axis");
    ExpectError("errors:\n  track_width_scale: 0", "track_width_scale");
    ExpectError("errors:\n  ir_noise: -0.1", "ir_noise");
    ExpectError("errors:\n  ir_gain: [1, -1]", "errors.ir_gain");
    ExpectError("errors:\n  seed: -1", "errors.seed");
    ExpectError("- just\n- a list", "expected a map");
    ExpectError("robot: {", "line");
}
