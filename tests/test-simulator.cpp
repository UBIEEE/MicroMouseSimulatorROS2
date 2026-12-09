#include "core/simulator.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

using namespace mms;

static constexpr double kPi = std::numbers::pi;

static void StepFor(Simulator &simulator, double seconds)
{
    const int steps = static_cast<int>(std::round(seconds / Simulator::kStepPeriod));
    for (int i = 0; i < steps; i++)
    {
        simulator.Step();
    }
}

static size_t FindSensor(const Config &config, std::string_view name)
{
    for (size_t i = 0; i < config.Robot.IR.Sensors.size(); i++)
    {
        if (config.Robot.IR.Sensors[i].Name == name)
        {
            return i;
        }
    }
    ADD_FAILURE() << "No sensor named " << name;
    return 0;
}

TEST(Simulator, StartsFlushAgainstStartCellWall)
{
    const Config config;
    Simulator simulator(config);

    const Pose pose = simulator.GetState().RobotPose;
    EXPECT_DOUBLE_EQ(pose.X, config.Maze.CellWidth / 2);
    EXPECT_DOUBLE_EQ(pose.Y, config.Maze.WallThickness / 2 + config.Robot.GetCenterToBack());
    EXPECT_DOUBLE_EQ(pose.Heading, kPi / 2);
    EXPECT_FALSE(simulator.GetState().IsColliding);
}

TEST(Simulator, StartFacesTheStartCellOpening)
{
    const Config config;
    Simulator simulator(config);

    // Bottom right start cell, open to the west.
    Maze maze = *Maze::Create(4, 4, {3, 0}, {1, 1}, {2, 2});
    maze.SetWall({3, 0}, Direction::North, true);
    maze.SetWall({3, 0}, Direction::West, false);
    simulator.SetMaze(maze);

    const Pose pose = simulator.GetState().RobotPose;
    EXPECT_NEAR(std::cos(pose.Heading), -1.0, 1e-9);
    EXPECT_DOUBLE_EQ(pose.X, 4 * config.Maze.CellWidth - config.Maze.WallThickness / 2 - config.Robot.GetCenterToBack());
    EXPECT_DOUBLE_EQ(pose.Y, config.Maze.CellWidth / 2);
}

TEST(Simulator, DrivesStraight)
{
    const Config config;
    Simulator simulator(config);
    const Pose start = simulator.GetState().RobotPose;

    simulator.SetVelocityCommand(0.5, 0.0);
    StepFor(simulator, 0.2);

    const SimulatorState state = simulator.GetState();
    EXPECT_NEAR(state.RobotPose.Y - start.Y, 100.0, 1e-6);
    EXPECT_NEAR(state.RobotPose.X, start.X, 1e-9);
    EXPECT_DOUBLE_EQ(state.LinearVelocity, 0.5);
    EXPECT_DOUBLE_EQ(state.AngularVelocity, 0.0);

    // 100mm of wheel travel.
    const double expectedTicks = 100.0 / (kPi * config.Robot.WheelDiameter) * config.Robot.EncoderResolution;
    EXPECT_NEAR(static_cast<double>(state.LeftEncoder), expectedTicks, 1.0);
    EXPECT_NEAR(static_cast<double>(state.RightEncoder), expectedTicks, 1.0);
}

TEST(Simulator, TurnsInPlace)
{
    const Config config;
    Simulator simulator(config);
    simulator.SetPose({.X = 450, .Y = 450, .Heading = 0.0}); // Middle of cell (2, 2)

    simulator.SetVelocityCommand(0.0, kPi); // Half a turn per second
    StepFor(simulator, 0.5);

    const SimulatorState state = simulator.GetState();
    EXPECT_NEAR(state.RobotPose.Heading, kPi / 2, 1e-9);
    EXPECT_NEAR(state.RobotPose.X, 450.0, 1e-9);
    EXPECT_NEAR(state.RobotPose.Y, 450.0, 1e-9);
    EXPECT_LT(state.LeftEncoder, 0);
    EXPECT_GT(state.RightEncoder, 0);
    EXPECT_NEAR(static_cast<double>(state.LeftEncoder), -static_cast<double>(state.RightEncoder), 1.0);
}

TEST(Simulator, WallsStopTheRobot)
{
    const Config config;
    Simulator simulator(config);
    simulator.SetPose({.X = 90, .Y = 90, .Heading = 0.0}); // Facing the start cell's east wall

    simulator.SetVelocityCommand(0.5, 0.0);
    StepFor(simulator, 0.5);

    SimulatorState state = simulator.GetState();
    EXPECT_TRUE(state.IsColliding);
    EXPECT_DOUBLE_EQ(state.LinearVelocity, 0.0);

    // The front of the robot stops at the wall.
    double maxX = 0.0;
    for (const Point &point : config.Robot.Outline)
    {
        maxX = std::max(maxX, point.X);
    }
    const double wallX = config.Maze.CellWidth - config.Maze.WallThickness / 2;
    EXPECT_NEAR(state.RobotPose.X + maxX, wallX, 1.0);
    EXPECT_LE(state.RobotPose.X + maxX, wallX);

    // The wheels keep slipping.
    const int64_t leftEncoder = state.LeftEncoder;
    StepFor(simulator, 0.1);
    EXPECT_GT(simulator.GetState().LeftEncoder, leftEncoder);

    // Unless collisions are off.
    simulator.SetCollisionsEnabled(false);
    StepFor(simulator, 0.1);
    state = simulator.GetState();
    EXPECT_FALSE(state.IsColliding);
    EXPECT_GT(state.RobotPose.X + maxX, wallX);
}

TEST(Simulator, IRSensorsNeedTheirEmitter)
{
    const Config config;
    Simulator simulator(config);
    simulator.Step();

    // In the start cell, with walls left and right.
    const size_t sideLeft = FindSensor(config, "side_left");
    const size_t sideRight = FindSensor(config, "side_right");

    SimulatorState state = simulator.GetState();
    EXPECT_TRUE(state.IRHitDistances[sideLeft].has_value());
    EXPECT_TRUE(state.IRHitDistances[sideRight].has_value());
    EXPECT_EQ(state.IRReadings[sideLeft], 0.0f);

    simulator.SetIREmitterOn(sideLeft, true);
    simulator.Step();

    state = simulator.GetState();
    EXPECT_TRUE(state.IREmittersOn[sideLeft]);
    EXPECT_GT(state.IRReadings[sideLeft], 0.0f);
    EXPECT_LE(state.IRReadings[sideLeft], 1.0f);
    EXPECT_EQ(state.IRReadings[sideRight], 0.0f);
}

TEST(Simulator, FrontSensorsGetStrongerCloserToAWall)
{
    const Config config;
    Simulator simulator(config);
    const size_t frontLeft = FindSensor(config, "front_left");
    simulator.SetIREmitterOn(frontLeft, true);

    // Facing east in cell (0, 1), whose east side is open in the default maze, towards the maze's outer wall.
    float lastReading = 0.0f;
    for (double x : {2740.0, 2760.0, 2780.0})
    {
        simulator.SetPose({.X = x, .Y = 270.0, .Heading = 0.0});
        simulator.Step();

        const float reading = simulator.GetState().IRReadings[frontLeft];
        EXPECT_GT(reading, lastReading);
        lastReading = reading;
    }
}

TEST(Simulator, ButtonsRelease)
{
    Simulator simulator;
    simulator.PressButton(1, 0.05);

    EXPECT_TRUE(simulator.GetState().ButtonsPressed[1]);
    EXPECT_FALSE(simulator.GetState().ButtonsPressed[0]);

    StepFor(simulator, 0.04);
    EXPECT_TRUE(simulator.GetState().ButtonsPressed[1]);

    // Pressing again extends the press.
    simulator.PressButton(1, 0.05);
    StepFor(simulator, 0.04);
    EXPECT_TRUE(simulator.GetState().ButtonsPressed[1]);

    StepFor(simulator, 0.02);
    EXPECT_FALSE(simulator.GetState().ButtonsPressed[1]);

    simulator.PressButton(99, 1.0); // Ignored
}

TEST(Simulator, CmdVelTimeout)
{
    Config config;
    config.Simulation.CmdVelTimeout = 0.1;
    Simulator simulator(config);

    simulator.SetVelocityCommand(0.1, 0.0);
    StepFor(simulator, 0.05);
    EXPECT_DOUBLE_EQ(simulator.GetState().LinearVelocity, 0.1);

    StepFor(simulator, 0.1);
    EXPECT_DOUBLE_EQ(simulator.GetState().LinearVelocity, 0.0);
}

TEST(Simulator, Accelerometer)
{
    Simulator simulator;
    simulator.SetPose({.X = 450, .Y = 450, .Heading = kPi / 2});

    simulator.SetVelocityCommand(0.1, 0.0);
    simulator.Step();
    EXPECT_GT(simulator.GetState().ForwardAcceleration, 0.0);

    StepFor(simulator, 0.1);
    EXPECT_DOUBLE_EQ(simulator.GetState().ForwardAcceleration, 0.0);

    simulator.SetVelocityCommand(0.1, 1.0); // Counter-clockwise, so the centripetal acceleration is to the left.
    StepFor(simulator, 0.01);
    EXPECT_NEAR(simulator.GetState().LeftAcceleration, 0.1, 1e-9);
}

TEST(Simulator, SetConfig)
{
    Simulator simulator;
    simulator.SetIREmitterOn(0, true);

    Config config;
    config.Robot.IR.Sensors = {{.Name = "front", .Position = {40.0, 0.0}, .Angle = 0.0}};
    config.Robot.Buttons = {"go"};
    config.Robot.BatteryVoltage = 4.2;
    const uint64_t generation = simulator.GetConfigGeneration();
    ASSERT_TRUE(simulator.SetConfig(config));

    EXPECT_NE(simulator.GetConfigGeneration(), generation);
    EXPECT_EQ(*simulator.GetConfig(), config);

    const SimulatorState state = simulator.GetState();
    EXPECT_EQ(state.IRReadings.size(), 1u);
    EXPECT_EQ(state.IREmittersOn, std::vector<bool>{false});
    EXPECT_EQ(state.ButtonsPressed.size(), 1u);
    EXPECT_DOUBLE_EQ(state.BatteryVoltage, 4.2);
}

TEST(Simulator, SetConfigWithMissingMazeChangesNothing)
{
    Simulator simulator;

    Config config;
    config.Robot.Buttons = {"go"};
    config.MazeFile = "/does/not/exist.txt";
    EXPECT_FALSE(simulator.SetConfig(config));
    EXPECT_EQ(simulator.GetConfig()->Robot.Buttons.size(), 4u);

    config.MazeFile.clear();
    config.Robot.TrackWidth = 0.0;
    EXPECT_FALSE(simulator.SetConfig(config));
}
