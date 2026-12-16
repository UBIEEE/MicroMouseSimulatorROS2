#include "core/simulator.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <numbers>
#include <vector>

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

TEST(Simulator, DecimalEncoderResolution)
{
    Config config;
    config.Robot.EncoderResolution = 117.257;
    config.Simulation.CmdVelTimeout = 0.0;
    Simulator simulator(config);
    simulator.SetPose({.X = 450, .Y = 450, .Heading = 0.0}); // Middle of cell (2, 2)

    // 10 turns, enough for the fraction to add up to several ticks.
    simulator.SetVelocityCommand(0.0, 4 * kPi);
    StepFor(simulator, 5.0);

    const SimulatorState state = simulator.GetState();
    const double expectedTicks = 10.0 * config.Robot.TrackWidth / config.Robot.WheelDiameter * 117.257;
    EXPECT_NEAR(static_cast<double>(state.LeftEncoder), -expectedTicks, 1.0);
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
    EXPECT_GT(simulator.GetState().Accelerometer[0], 0.0);

    StepFor(simulator, 0.1);
    EXPECT_DOUBLE_EQ(simulator.GetState().Accelerometer[0], 0.0);

    simulator.SetVelocityCommand(0.1, 1.0); // Counter-clockwise, so the centripetal acceleration is to the left.
    StepFor(simulator, 0.01);
    EXPECT_NEAR(simulator.GetState().Accelerometer[1], 0.1, 1e-9);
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

//
// IR beams
//

TEST(Simulator, IRBeams)
{
    const Config config;
    Simulator simulator(config);
    const size_t sideLeft = FindSensor(config, "side_left");
    const size_t sideRight = FindSensor(config, "side_right");

    // Only while the emitter is on.
    simulator.Step();
    ASSERT_EQ(simulator.GetIRBeams().size(), config.Robot.IR.Sensors.size());
    EXPECT_TRUE(simulator.GetIRBeams()[sideLeft].empty());

    simulator.SetIREmitterOn(sideLeft, true);
    simulator.Step();
    const std::vector<IRBeamRay> rays = simulator.GetIRBeams()[sideLeft];
    EXPECT_TRUE(simulator.GetIRBeams()[sideRight].empty());
    ASSERT_GT(rays.size(), 1u);
    ASSERT_EQ(rays.size() % 2, 1u);

    // Symmetric about the axis, strongest on it, and fading out to the edges.
    const IRBeamRay &axis = rays[rays.size() / 2];
    EXPECT_NEAR(axis.Angle, 0.0, 1e-9);
    EXPECT_DOUBLE_EQ(axis.Strength, 1.0);
    ASSERT_TRUE(axis.HitDistance.has_value());
    EXPECT_NEAR(*axis.HitDistance, simulator.GetState().IRHitDistances[sideLeft].value(), 1e-9);
    for (size_t i = 0; i < rays.size() / 2; i++)
    {
        const IRBeamRay &opposite = rays[rays.size() - 1 - i];
        EXPECT_NEAR(rays[i].Angle, -opposite.Angle, 1e-9);
        EXPECT_NEAR(rays[i].Strength, opposite.Strength, 1e-9);
        EXPECT_LT(rays[i].Strength, rays[i + 1].Strength);
    }
    EXPECT_LT(rays.front().Strength, 0.05);
}

TEST(Simulator, IRBeamsPersistThenGo)
{
    const Config config;
    Simulator simulator(config);

    // A robot that turns its emitters on one at a time still shows all of its beams.
    const size_t count = config.Robot.IR.Sensors.size();
    for (size_t step = 0; step < 20; step++)
    {
        for (size_t i = 0; i < count; i++)
        {
            simulator.SetIREmitterOn(i, step % count == i);
        }
        simulator.Step();
    }
    for (const std::vector<IRBeamRay> &rays : simulator.GetIRBeams())
    {
        EXPECT_FALSE(rays.empty());
    }

    for (size_t i = 0; i < count; i++)
    {
        simulator.SetIREmitterOn(i, false);
    }
    StepFor(simulator, Simulator::kIRBeamPersistence + 0.002);
    for (const std::vector<IRBeamRay> &rays : simulator.GetIRBeams())
    {
        EXPECT_TRUE(rays.empty());
    }
}

TEST(Simulator, IRBeamWithNoWidth)
{
    Config config;
    config.Robot.IR.EmitterHalfAngle = 0.0;
    Simulator simulator(config);
    simulator.SetIREmitterOn(0, true);
    simulator.Step();

    const std::vector<IRBeamRay> rays = simulator.GetIRBeams()[0];
    ASSERT_EQ(rays.size(), 1u);
    EXPECT_DOUBLE_EQ(rays[0].Angle, 0.0);
    EXPECT_DOUBLE_EQ(rays[0].Strength, 1.0);
}

//
// Hand
//

TEST(Simulator, WaveHand)
{
    Config config;
    config.Robot.IR.Sensors.push_back({.Name = "front", .Position = {40.0, 0.0}, .Angle = 360.0}); // Not wrapped
    Simulator simulator(config);
    for (size_t i = 0; i < config.Robot.IR.Sensors.size(); i++)
    {
        simulator.SetIREmitterOn(i, true);
    }
    simulator.Step();
    const SimulatorState before = simulator.GetState();

    // Only the sensors that face forward see it, in their readings, distances and beams.
    simulator.WaveHand(0.1);
    simulator.Step();
    const SimulatorState during = simulator.GetState();
    const double handDistance = 2.0 * config.Robot.IR.SaturationDistance;
    for (const char *name : {"front_left", "front_right", "front"})
    {
        const size_t i = FindSensor(config, name);
        EXPECT_NEAR(during.IRReadings[i], 0.25f, 1e-5f) << name;
        EXPECT_GT(during.IRReadings[i], before.IRReadings[i] + 0.1f) << name;
        EXPECT_EQ(during.IRHitDistances[i], handDistance) << name;
        for (const IRBeamRay &ray : simulator.GetIRBeams()[i])
        {
            EXPECT_LE(ray.HitDistance.value(), handDistance) << name;
        }
    }
    for (const char *name : {"side_left", "side_right"})
    {
        const size_t i = FindSensor(config, name);
        EXPECT_EQ(during.IRReadings[i], before.IRReadings[i]) << name;
        EXPECT_EQ(during.IRHitDistances[i], before.IRHitDistances[i]) << name;
    }

    StepFor(simulator, 0.11);
    EXPECT_EQ(simulator.GetState().IRReadings, before.IRReadings);
    EXPECT_EQ(simulator.GetState().IRHitDistances, before.IRHitDistances);
}

TEST(Simulator, WaveHandBehindAWall)
{
    const Config config;
    Simulator simulator(config);
    const size_t frontLeft = FindSensor(config, "front_left");
    simulator.SetIREmitterOn(frontLeft, true);
    simulator.SetPose({.X = 120, .Y = 90, .Heading = 0.0}); // Nearly touching the start cell's east wall.
    simulator.Step();
    const float reading = simulator.GetState().IRReadings[frontLeft];

    // The wall is closer than the hand, so it hides it.
    simulator.WaveHand(0.1);
    simulator.Step();
    EXPECT_EQ(simulator.GetState().IRReadings[frontLeft], reading);
}

//
// Hardware errors
//

// Enabled, but with no errors, so that a test can add only the ones it's for.
static ErrorConfig NoErrors()
{
    ErrorConfig errors = ErrorConfig::Ideal();
    errors.Enabled = true;
    return errors;
}

struct Statistics
{
    double Mean = 0.0, StandardDeviation = 0.0;
};

// Of a value sampled after each step.
static Statistics Sample(Simulator &simulator, const std::function<double(const SimulatorState &)> &getValue)
{
    constexpr int kSamples = 10000;
    double sum = 0.0;
    double sumOfSquares = 0.0;
    for (int i = 0; i < kSamples; i++)
    {
        simulator.Step();
        const double value = getValue(simulator.GetState());
        sum += value;
        sumOfSquares += value * value;
    }
    const double mean = sum / kSamples;
    return {.Mean = mean, .StandardDeviation = std::sqrt(std::max(sumOfSquares / kSamples - mean * mean, 0.0))};
}

static constexpr double kDegreesToRadians = kPi / 180.0;

TEST(Simulator, ErrorsAreOffByDefault)
{
    Simulator simulator;
    simulator.SetPose({.X = 450, .Y = 450, .Heading = 0.0});
    simulator.SetVelocityCommand(0.0, 1.0);
    StepFor(simulator, 0.1);

    const SimulatorState state = simulator.GetState();
    EXPECT_DOUBLE_EQ(state.Gyro[0], 0.0);
    EXPECT_DOUBLE_EQ(state.Gyro[1], 0.0);
    EXPECT_DOUBLE_EQ(state.Gyro[2], 1.0);
    EXPECT_DOUBLE_EQ(state.Accelerometer[2], 9.80665);
    for (float reading : state.IRReadings)
    {
        EXPECT_EQ(reading, 0.0f);
    }
}

TEST(Simulator, IMUErrors)
{
    Simulator simulator;
    ErrorConfig errors = NoErrors();
    errors.GyroBias = {-2.0, 0.0, 1.0};
    errors.GyroNoise = 0.5;
    errors.AccelerometerBias = {0.1, -0.2, 0.3};
    errors.AccelerometerNoise = 0.05;
    simulator.SetErrors(errors);
    const double startHeading = simulator.GetState().RobotPose.Heading;

    // Standing still, it reads its biases plus noise.
    for (size_t axis = 0; axis < 3; axis++)
    {
        const Statistics gyro =
            Sample(simulator, [&](const SimulatorState &state) { return state.Gyro[axis] / kDegreesToRadians; });
        EXPECT_NEAR(gyro.Mean, errors.GyroBias[axis], 0.02);
        EXPECT_NEAR(gyro.StandardDeviation, 0.5, 0.02);

        const Statistics accelerometer =
            Sample(simulator, [&](const SimulatorState &state) { return state.Accelerometer[axis]; });
        EXPECT_NEAR(accelerometer.Mean, errors.AccelerometerBias[axis] + (axis == 2 ? 9.80665 : 0.0), 0.002);
        EXPECT_NEAR(accelerometer.StandardDeviation, 0.05, 0.002);
    }

    // The robot itself didn't turn.
    EXPECT_DOUBLE_EQ(simulator.GetState().RobotPose.Heading, startHeading);
    EXPECT_DOUBLE_EQ(simulator.GetState().AngularVelocity, 0.0);
}

TEST(Simulator, GyroScale)
{
    Simulator simulator;
    simulator.SetPose({.X = 450, .Y = 450, .Heading = 0.0});
    ErrorConfig errors = NoErrors();
    errors.GyroScale = 1.02;
    simulator.SetErrors(errors);

    simulator.SetVelocityCommand(0.0, 2.0);
    simulator.Step();
    EXPECT_NEAR(simulator.GetState().Gyro[2], 2.04, 1e-9);
    EXPECT_NEAR(simulator.GetState().AngularVelocity, 2.0, 1e-9);
}

TEST(Simulator, WheelDiameterErrors)
{
    const Config config;
    Simulator simulator(config);
    simulator.SetCollisionsEnabled(false);
    ErrorConfig errors = NoErrors();

    // Wheels bigger than configured: the encoders count 100mm, but the robot covers 102mm.
    errors.LeftWheelDiameterScale = 1.02;
    errors.RightWheelDiameterScale = 1.02;
    simulator.SetErrors(errors);
    simulator.SetPose({.X = 450, .Y = 450, .Heading = 0.0});
    simulator.SetVelocityCommand(0.1, 0.0);
    StepFor(simulator, 1.0);

    SimulatorState state = simulator.GetState();
    const double expectedTicks = 100.0 / (kPi * config.Robot.WheelDiameter) * config.Robot.EncoderResolution;
    EXPECT_NEAR(static_cast<double>(state.LeftEncoder), expectedTicks, 1.0);
    EXPECT_NEAR(static_cast<double>(state.RightEncoder), expectedTicks, 1.0);
    EXPECT_NEAR(state.RobotPose.X, 552.0, 1e-6);

    // Mismatched wheels: the robot curves towards the smaller one, although its encoders say it drove straight.
    errors.LeftWheelDiameterScale = 1.01;
    errors.RightWheelDiameterScale = 0.99;
    simulator.SetErrors(errors);
    simulator.SetPose({.X = 450, .Y = 450, .Heading = 0.0});
    simulator.SetVelocityCommand(0.1, 0.0);
    StepFor(simulator, 1.0);

    state = simulator.GetState();
    EXPECT_NEAR(state.RobotPose.Heading, (99.0 - 101.0) / config.Robot.TrackWidth, 1e-6);
    EXPECT_NEAR(static_cast<double>(state.LeftEncoder - state.RightEncoder), 0.0, 1.0);
}

TEST(Simulator, TrackWidthError)
{
    const Config config;
    Simulator simulator(config);
    simulator.SetPose({.X = 450, .Y = 450, .Heading = 0.0});
    ErrorConfig errors = NoErrors();
    errors.TrackWidthScale = 1.1;
    simulator.SetErrors(errors);

    // The encoders count a quarter turn, but the robot turns less.
    simulator.SetVelocityCommand(0.0, kPi / 2);
    StepFor(simulator, 1.0);

    const SimulatorState state = simulator.GetState();
    EXPECT_NEAR(state.RobotPose.Heading, kPi / 2 / 1.1, 1e-6);
    const double expectedTicks =
        config.Robot.TrackWidth / 4.0 / config.Robot.WheelDiameter * config.Robot.EncoderResolution;
    EXPECT_NEAR(static_cast<double>(state.RightEncoder), expectedTicks, 1.0);
}

TEST(Simulator, WheelSlip)
{
    const Config config;
    Simulator simulator(config);
    simulator.SetCollisionsEnabled(false);
    simulator.SetPose({.X = 450, .Y = 450, .Heading = 0.0});
    ErrorConfig errors = NoErrors();
    errors.SlipPerAcceleration = 0.01;
    simulator.SetErrors(errors);

    // Ramp up at 5 m/s^2, so the wheels turn 5% faster than the robot moves.
    for (int i = 1; i <= 100; i++)
    {
        simulator.SetVelocityCommand(0.005 * i, 0.0);
        simulator.Step();
    }
    EXPECT_NEAR(simulator.GetState().LinearVelocity, 0.5 / 1.05, 1e-9);

    // No slip at a constant speed.
    StepFor(simulator, 0.1);
    EXPECT_NEAR(simulator.GetState().LinearVelocity, 0.5, 1e-9);

    // Braking, the robot moves faster than its wheels turn.
    for (int i = 1; i <= 50; i++)
    {
        simulator.SetVelocityCommand(0.5 - 0.005 * i, 0.0);
        simulator.Step();
    }
    EXPECT_NEAR(simulator.GetState().LinearVelocity, 0.25 / 0.95, 1e-9);

    // Even an instant change to a high speed settles at that speed.
    simulator.SetVelocityCommand(5.0, 0.0);
    StepFor(simulator, 0.05);
    EXPECT_NEAR(simulator.GetState().LinearVelocity, 5.0, 1e-9);
}

TEST(Simulator, IRErrors)
{
    const Config config;
    Simulator simulator(config);
    const size_t sideLeft = FindSensor(config, "side_left");
    simulator.SetIREmitterOn(sideLeft, true);
    simulator.Step();
    const float idealReading = simulator.GetState().IRReadings[sideLeft];
    ASSERT_GT(idealReading, 0.0f);
    ASSERT_LT(idealReading, 0.9f);

    ErrorConfig errors = NoErrors();
    errors.IRGain = {0.5};
    errors.IRAmbient = 0.02;
    simulator.SetErrors(errors);
    simulator.Step();
    EXPECT_NEAR(simulator.GetState().IRReadings[sideLeft], 0.5f * idealReading + 0.02f, 1e-6f);

    // With its emitter off, a sensor only sees ambient light.
    simulator.SetIREmitterOn(sideLeft, false);
    simulator.Step();
    EXPECT_NEAR(simulator.GetState().IRReadings[sideLeft], 0.02f, 1e-6f);

    // Noise, around a level that isn't clamped.
    errors.IRAmbient = 0.5;
    errors.IRNoise = 0.01;
    simulator.SetErrors(errors);
    const Statistics reading =
        Sample(simulator, [&](const SimulatorState &state) { return state.IRReadings[sideLeft]; });
    EXPECT_NEAR(reading.Mean, 0.5, 0.001);
    EXPECT_NEAR(reading.StandardDeviation, 0.01, 0.0005);
}

TEST(Simulator, ErrorsAreRepeatable)
{
    Config config;
    config.Errors.Enabled = true;
    Simulator simulator(config);
    Simulator same(config);
    config.Errors.Seed++;
    Simulator different(config);

    bool isDifferent = false;
    for (int i = 0; i < 100; i++)
    {
        for (Simulator *each : {&simulator, &same, &different})
        {
            each->Step();
        }
        const SimulatorState state = simulator.GetState();
        ASSERT_EQ(state.Gyro, same.GetState().Gyro);
        ASSERT_EQ(state.Accelerometer, same.GetState().Accelerometer);
        ASSERT_EQ(state.IRReadings, same.GetState().IRReadings);
        isDifferent = isDifferent || state.Gyro != different.GetState().Gyro;
    }
    EXPECT_TRUE(isDifferent);
}

TEST(Simulator, SetConfigSetsErrors)
{
    Simulator simulator;
    Config config;
    config.Errors.Enabled = true;
    config.Errors.GyroNoise = 3.0;
    ASSERT_TRUE(simulator.SetConfig(config));
    EXPECT_EQ(simulator.GetErrors(), config.Errors);

    // Changing them afterwards leaves the configuration alone, and turning them off makes the robot ideal again.
    ErrorConfig errors = config.Errors;
    errors.Enabled = false;
    simulator.SetErrors(errors);
    simulator.Step();
    EXPECT_EQ(simulator.GetErrors(), errors);
    EXPECT_EQ(*simulator.GetConfig(), config);
    EXPECT_EQ(simulator.GetState().Gyro, (std::array<double, 3>{}));
}
