#include "simulator.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <numbers>
#include <utility>

namespace mms
{

namespace
{

// Angular velocities smaller than this are treated as straight-line motion when integrating the pose.
constexpr double kStraightLineEpsilon = 1e-9; // rad/s

// How far the robot must be inside of a wall to be colliding with it, so that just touching a wall isn't a collision.
constexpr double kCollisionTolerance = 1e-3; // mm

constexpr size_t kAccelerometerWindowSteps = 10;

constexpr size_t kIRRaysPerBeam = 31;
constexpr double kIRBeamSpread = 2.5; // Sample out to this many combined half-intensity angles either side.

constexpr double DegreesToRadians(double degrees)
{
    return degrees * std::numbers::pi / 180.0;
}

// Transform a point from the robot frame (+X forward, +Y left) into the world frame.
std::pair<double, double> RobotToWorld(const Pose &pose, const Point &point)
{
    const double c = std::cos(pose.Heading);
    const double s = std::sin(pose.Heading);
    return {pose.X + point.X * c - point.Y * s, pose.Y + point.X * s + point.Y * c};
}

int64_t GetTickPosition(double angle, int resolution)
{
    const double tickSeparation = 2.0 * std::numbers::pi / resolution;
    return static_cast<int64_t>(std::floor(angle / tickSeparation));
}

/**
 * Slab-method intersection of the ray origin + t * dir, t in [0, maxT], with an axis-aligned box.
 *
 * @return The entry t and the axis that was hit (0 = X face, 1 = Y face, -1 = the ray starts inside), or nullopt if
 * there is no hit.
 */
std::optional<std::pair<double, int>> IntersectRayBox(double originX, double originY, double dirX, double dirY,
                                                      double maxT, double minX, double minY, double maxX, double maxY)
{
    double tEnter = 0.0;
    double tExit = maxT;
    int axis = -1;

    const double origins[2] = {originX, originY};
    const double dirs[2] = {dirX, dirY};
    const double mins[2] = {minX, minY};
    const double maxs[2] = {maxX, maxY};

    for (int i = 0; i < 2; i++)
    {
        if (std::abs(dirs[i]) < 1e-12)
        {
            if (origins[i] < mins[i] || origins[i] > maxs[i])
            {
                return std::nullopt;
            }
            continue;
        }

        double t0 = (mins[i] - origins[i]) / dirs[i];
        double t1 = (maxs[i] - origins[i]) / dirs[i];
        if (t0 > t1)
        {
            std::swap(t0, t1);
        }

        if (t0 > tEnter)
        {
            tEnter = t0;
            axis = i;
        }
        tExit = std::min(tExit, t1);

        if (tEnter > tExit)
        {
            return std::nullopt;
        }
    }

    return std::make_pair(tEnter, axis);
}

} // namespace

Simulator::Simulator(const Config &config)
{
    ApplyConfigUnlocked(config);
    SetMazeUnlocked(Maze());
}

void Simulator::Step()
{
    std::lock_guard lock(m_mutex);
    m_steps++;

    SimulateMovement();
    SimulateVision();
    SimulateButtons();
}

void Simulator::SimulateMovement()
{
    const RobotConfig &robot = m_config->Robot;

    const double timeout = m_config->Simulation.CmdVelTimeout;
    if (timeout > 0.0 && GetTimeUnlocked() - m_lastCommandTime > timeout)
    {
        m_commandedLinearVelocity = 0.0;
        m_commandedAngularVelocity = 0.0;
    }

    // Without a motor model, the robot moves at exactly the commanded velocities.
    m_linearVelocity = m_commandedLinearVelocity;
    m_angularVelocity = m_commandedAngularVelocity;

    const double trackWidth = robot.TrackWidth / 1000.0; // m
    double leftWheelVelocity = m_linearVelocity - m_angularVelocity * trackWidth / 2.0;
    double rightWheelVelocity = m_linearVelocity + m_angularVelocity * trackWidth / 2.0;

    // Velocities are held constant over the step, so the robot follows an exact arc.
    {
        const double dt = kStepPeriod;
        const double v = m_linearVelocity * 1000.0; // mm/s
        const double w = m_angularVelocity;

        Pose next = m_pose;
        if (std::abs(w) < kStraightLineEpsilon)
        {
            next.X += v * dt * std::cos(m_pose.Heading);
            next.Y += v * dt * std::sin(m_pose.Heading);
        }
        else
        {
            const double radius = v / w;
            next.Heading = m_pose.Heading + w * dt;
            next.X += radius * (std::sin(next.Heading) - std::sin(m_pose.Heading));
            next.Y -= radius * (std::cos(next.Heading) - std::cos(m_pose.Heading));
        }

        m_isColliding = m_areCollisionsEnabled && IsPoseColliding(next);
        if (m_isColliding)
        {
            // Blocked by a wall: the chassis stops, but the wheels keep turning (slipping) at the commanded speed, so
            // the encoders still count, just like a real robot pushing against a wall.
            m_linearVelocity = 0.0;
            m_angularVelocity = 0.0;
        }
        else
        {
            m_pose = next;
        }
    }

    // Accelerometer
    {
        m_linearVelocityHistory.pop_front();
        m_linearVelocityHistory.push_back(m_linearVelocity);

        const double window = static_cast<double>(kAccelerometerWindowSteps) * kStepPeriod;
        m_forwardAcceleration = (m_linearVelocityHistory.back() - m_linearVelocityHistory.front()) / window;
    }

    // Encoders, from the absolute wheel angles so that no tick is lost or counted twice.
    {
        const double wheelRadius = robot.WheelDiameter / 2000.0; // m
        m_leftWheelRotation += leftWheelVelocity / wheelRadius * kStepPeriod;
        m_rightWheelRotation += rightWheelVelocity / wheelRadius * kStepPeriod;

        m_leftEncoder = GetTickPosition(m_leftWheelRotation, robot.EncoderResolution);
        m_rightEncoder = GetTickPosition(m_rightWheelRotation, robot.EncoderResolution);
    }
}

void Simulator::BuildIRBeamFan()
{
    m_irRayAngles.clear();
    m_irRayWeights.clear();

    const IRConfig &ir = m_config->Robot.IR;
    const double emitterHalfAngle = DegreesToRadians(ir.EmitterHalfAngle);
    const double receiverHalfAngle = DegreesToRadians(ir.ReceiverHalfAngle);
    if (emitterHalfAngle <= 0.0 || receiverHalfAngle <= 0.0)
    {
        // An infinitely narrow emitter or receiver only sees along its axis.
        m_irRayAngles.push_back(0.0);
        m_irRayWeights.push_back(1.0);
        return;
    }

    /**
     * Emitter output and receiver sensitivity each follow cos^m(theta), with m chosen so cos^m(halfAngle) = 0.5. Light
     * has to go out and come back, so each ray is weighted by the product: cos^(mEmitter + mReceiver)(theta).
     */
    auto PatternExponent = [](double halfAngle) { return -std::log(2.0) / std::log(std::cos(halfAngle)); };
    const double m = PatternExponent(emitterHalfAngle) + PatternExponent(receiverHalfAngle);

    // Sample out to a multiple of the combined pattern's half-intensity angle, where cos^m(angle) = 0.5.
    const double combinedHalfAngle = std::acos(std::pow(0.5, 1.0 / m));
    const double maxAngle = std::min(kIRBeamSpread * combinedHalfAngle, std::numbers::pi / 2.0 - 1e-6);

    double totalWeight = 0.0;
    for (size_t i = 0; i < kIRRaysPerBeam; i++)
    {
        const double t = static_cast<double>(i) / static_cast<double>(kIRRaysPerBeam - 1); // 0 to 1
        const double angle = -maxAngle + 2.0 * maxAngle * t;
        const double weight = std::pow(std::cos(angle), m);

        m_irRayAngles.push_back(angle);
        m_irRayWeights.push_back(weight);
        totalWeight += weight;
    }

    // Normalize so a flat wall straight ahead reads the same as a single ray would.
    for (double &weight : m_irRayWeights)
    {
        weight /= totalWeight;
    }
}

void Simulator::SimulateVision()
{
    const IRConfig &ir = m_config->Robot.IR;

    for (size_t i = 0; i < ir.Sensors.size(); i++)
    {
        const IRSensorConfig &sensor = ir.Sensors[i];
        const auto [worldX, worldY] = RobotToWorld(m_pose, sensor.Position);
        const double axisAngle = m_pose.Heading + DegreesToRadians(sensor.Angle);

        m_irHitDistances[i] =
            CastRay(worldX, worldY, std::cos(axisAngle), std::sin(axisAngle), ir.MaxRange, /*cosIncidence=*/nullptr);

        if (!m_irEmittersOn[i])
        {
            m_irReadings[i] = 0.0f;
            continue;
        }

        /**
         * Sum the light returned along each ray of the fan. Each ray covers a fixed slice of angle, so the patch of
         * wall it lights grows with d^2 / cos(incidence) while a matte wall reflects in proportion to cos(incidence):
         * the returned intensity is weight * cos(incidence) / d^2. Rays that miss the wall (e.g. past a wall's end)
         * contribute nothing, which gives a gradual drop-off as the beam slides off an edge.
         */
        double intensity = 0.0;
        for (size_t ray = 0; ray < m_irRayAngles.size(); ray++)
        {
            const double angle = axisAngle + m_irRayAngles[ray];
            double cosIncidence = 1.0;
            const std::optional<double> distance =
                CastRay(worldX, worldY, std::cos(angle), std::sin(angle), ir.MaxRange, &cosIncidence);
            if (!distance)
            {
                continue;
            }

            const double ratio = ir.SaturationDistance / std::max(*distance, 1e-6);
            intensity += m_irRayWeights[ray] * ratio * ratio * cosIncidence;
        }

        m_irReadings[i] = static_cast<float>(std::clamp(intensity, 0.0, 1.0));
    }
}

void Simulator::SimulateButtons()
{
    const double now = GetTimeUnlocked();
    for (Button &button : m_buttons)
    {
        if (button.IsPressed && now >= button.ReleaseTime)
        {
            button.IsPressed = false;
        }
    }
}

bool Simulator::IsPoseColliding(const Pose &pose) const
{
    const std::vector<Point> &outline = m_config->Robot.Outline;

    std::vector<std::pair<double, double>> worldPoints;
    worldPoints.reserve(outline.size());

    // Broad phase: only boxes overlapping the outline's bounding box can collide.
    Box bounds{std::numeric_limits<double>::max(), std::numeric_limits<double>::max(),
               std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest()};
    for (const Point &point : outline)
    {
        const auto [x, y] = worldPoints.emplace_back(RobotToWorld(pose, point));
        bounds.MinX = std::min(bounds.MinX, x);
        bounds.MinY = std::min(bounds.MinY, y);
        bounds.MaxX = std::max(bounds.MaxX, x);
        bounds.MaxY = std::max(bounds.MaxY, y);
    }

    // The outline overlaps a box if any outline edge crosses it. Boxes completely inside the outline are not detected,
    // but with 1ms steps an edge always touches a wall before the wall could get fully inside the robot.
    for (const Box &box : m_wallBoxes)
    {
        if (box.MaxX < bounds.MinX || box.MinX > bounds.MaxX || box.MaxY < bounds.MinY || box.MinY > bounds.MaxY)
        {
            continue;
        }

        for (size_t i = 0; i < worldPoints.size(); i++)
        {
            const auto [ax, ay] = worldPoints[i];
            const auto [bx, by] = worldPoints[(i + 1) % worldPoints.size()];

            if (IntersectRayBox(ax, ay, bx - ax, by - ay, 1.0, box.MinX + kCollisionTolerance,
                                box.MinY + kCollisionTolerance, box.MaxX - kCollisionTolerance,
                                box.MaxY - kCollisionTolerance))
            {
                return true;
            }
        }
    }

    return false;
}

std::optional<double> Simulator::CastRay(double originX, double originY, double dirX, double dirY, double maxDistance,
                                         double *cosIncidence) const
{
    std::optional<double> closest;
    int closestAxis = -1;

    // Broad phase: only boxes overlapping the bounding box of the whole ray can be hit.
    const double endX = originX + dirX * maxDistance;
    const double endY = originY + dirY * maxDistance;
    const Box rayBounds{std::min(originX, endX), std::min(originY, endY), std::max(originX, endX),
                        std::max(originY, endY)};

    for (const Box &box : m_wallBoxes)
    {
        if (box.MaxX < rayBounds.MinX || box.MinX > rayBounds.MaxX || box.MaxY < rayBounds.MinY ||
            box.MinY > rayBounds.MaxY)
        {
            continue;
        }

        const double limit = closest.value_or(maxDistance);
        if (auto hit = IntersectRayBox(originX, originY, dirX, dirY, limit, box.MinX, box.MinY, box.MaxX, box.MaxY))
        {
            if (!closest || hit->first < *closest)
            {
                closest = hit->first;
                closestAxis = hit->second;
            }
        }
    }

    if (cosIncidence)
    {
        // Faces are axis-aligned, so the cosine of the incidence angle is the ray's component along the face normal.
        *cosIncidence = closestAxis == 0 ? std::abs(dirX) : closestAxis == 1 ? std::abs(dirY) : 1.0;
    }

    return closest;
}

void Simulator::RebuildWallBoxes()
{
    m_wallBoxes.clear();

    const double cell = m_config->Maze.CellWidth;
    const double half = m_config->Maze.WallThickness / 2.0;
    const int width = m_maze.GetWidth();
    const int height = m_maze.GetHeight();

    // Posts at every lattice point (real mazes always have them).
    for (int y = 0; y <= height; y++)
    {
        for (int x = 0; x <= width; x++)
        {
            m_wallBoxes.push_back({x * cell - half, y * cell - half, x * cell + half, y * cell + half});
        }
    }

    // Walls between posts. Each cell contributes its south and west walls, and the last row/column their north/east.
    for (int y = 0; y < height; y++)
    {
        for (int x = 0; x < width; x++)
        {
            const Cell cellCoordinate{x, y};
            const double left = x * cell;
            const double bottom = y * cell;

            if (m_maze.IsWall(cellCoordinate, Direction::South))
            {
                m_wallBoxes.push_back({left + half, bottom - half, left + cell - half, bottom + half});
            }
            if (m_maze.IsWall(cellCoordinate, Direction::West))
            {
                m_wallBoxes.push_back({left - half, bottom + half, left + half, bottom + cell - half});
            }
            if (y == height - 1 && m_maze.IsWall(cellCoordinate, Direction::North))
            {
                m_wallBoxes.push_back({left + half, bottom + cell - half, left + cell - half, bottom + cell + half});
            }
            if (x == width - 1 && m_maze.IsWall(cellCoordinate, Direction::East))
            {
                m_wallBoxes.push_back({left + cell - half, bottom + half, left + cell + half, bottom + cell - half});
            }
        }
    }
}

//
// State
//

SimulatorState Simulator::GetState() const
{
    std::lock_guard lock(m_mutex);

    return SimulatorState{
        .Time = GetTimeUnlocked(),
        .RobotPose = m_pose,
        .IsColliding = m_isColliding,
        .LinearVelocity = m_linearVelocity,
        .AngularVelocity = m_angularVelocity,
        .CommandedLinearVelocity = m_commandedLinearVelocity,
        .CommandedAngularVelocity = m_commandedAngularVelocity,
        .ForwardAcceleration = m_forwardAcceleration,
        // Centripetal acceleration points towards the center of the turn: left when turning counter-clockwise.
        .LeftAcceleration = m_linearVelocity * m_angularVelocity,
        .LeftEncoder = m_leftEncoder,
        .RightEncoder = m_rightEncoder,
        .IRReadings = m_irReadings,
        .IRHitDistances = m_irHitDistances,
        .IREmittersOn = m_irEmittersOn,
        .ButtonsPressed = [this] {
            std::vector<bool> pressed;
            for (const Button &button : m_buttons)
            {
                pressed.push_back(button.IsPressed);
            }
            return pressed;
        }(),
        .BatteryVoltage = m_batteryVoltage,
        .BuzzerFrequency = m_buzzerFrequency,
    };
}

//
// Configuration
//

std::expected<void, std::string> Simulator::SetConfig(const Config &config)
{
    if (std::string error = config.Validate(); !error.empty())
    {
        return std::unexpected(std::move(error));
    }

    std::optional<Maze> maze;
    if (!config.MazeFile.empty())
    {
        std::expected<Maze, std::string> result = Maze::ParseFromFile(config.MazeFile);
        if (!result)
        {
            return std::unexpected(std::format("{}: {}", config.MazeFile.string(), result.error()));
        }
        maze = std::move(*result);
    }

    std::lock_guard lock(m_mutex);
    ApplyConfigUnlocked(config);
    SetMazeUnlocked(maze ? *maze : m_maze);
    return {};
}

std::expected<void, std::string> Simulator::LoadConfig(const std::filesystem::path &path)
{
    std::expected<Config, std::string> config = LoadConfigFile(path);
    if (!config)
    {
        return std::unexpected(config.error());
    }
    return SetConfig(*config);
}

void Simulator::ApplyConfigUnlocked(const Config &config)
{
    m_config = std::make_shared<const Config>(config);
    m_configGeneration++;

    m_areCollisionsEnabled = config.Simulation.Collisions;
    m_batteryVoltage = config.Robot.BatteryVoltage;
    m_lastCommandTime = GetTimeUnlocked();

    const size_t sensorCount = config.Robot.IR.Sensors.size();
    m_irEmittersOn.assign(sensorCount, false);
    m_irReadings.assign(sensorCount, 0.0f);
    m_irHitDistances.assign(sensorCount, std::nullopt);
    BuildIRBeamFan();

    m_buttons.assign(config.Robot.Buttons.size(), Button());
}

std::shared_ptr<const Config> Simulator::GetConfig() const
{
    std::lock_guard lock(m_mutex);
    return m_config;
}

uint64_t Simulator::GetConfigGeneration() const
{
    std::lock_guard lock(m_mutex);
    return m_configGeneration;
}

//
// Maze
//

std::expected<void, std::string> Simulator::LoadMaze(const std::filesystem::path &path)
{
    std::expected<Maze, std::string> maze = Maze::ParseFromFile(path);
    if (!maze)
    {
        return std::unexpected(std::format("{}: {}", path.string(), maze.error()));
    }

    SetMaze(*maze);
    return {};
}

std::expected<void, std::string> Simulator::SaveMaze(const std::filesystem::path &path) const
{
    if (auto result = GetMaze().SaveToFile(path); !result)
    {
        return std::unexpected(std::format("{}: {}", path.string(), result.error()));
    }
    return {};
}

void Simulator::SetMaze(const Maze &maze)
{
    std::lock_guard lock(m_mutex);
    SetMazeUnlocked(maze);
}

void Simulator::SetMazeUnlocked(const Maze &maze)
{
    m_maze = maze;
    RebuildWallBoxes();
    MoveToStartUnlocked();
}

Maze Simulator::GetMaze() const
{
    std::lock_guard lock(m_mutex);
    return m_maze;
}

void Simulator::SetMazeWall(Cell cell, Direction direction, bool isPresent)
{
    std::lock_guard lock(m_mutex);
    m_maze.SetWall(cell, direction, isPresent);
    RebuildWallBoxes();
}

//
// Inputs
//

void Simulator::SetVelocityCommand(double linearVelocity, double angularVelocity)
{
    std::lock_guard lock(m_mutex);
    m_commandedLinearVelocity = linearVelocity;
    m_commandedAngularVelocity = angularVelocity;
    m_lastCommandTime = GetTimeUnlocked();
}

void Simulator::SetIREmitterOn(size_t sensorIndex, bool isOn)
{
    std::lock_guard lock(m_mutex);
    if (sensorIndex < m_irEmittersOn.size())
    {
        m_irEmittersOn[sensorIndex] = isOn;
    }
}

void Simulator::SetBuzzerFrequency(double frequency)
{
    std::lock_guard lock(m_mutex);
    m_buzzerFrequency = std::max(frequency, 0.0);
}

void Simulator::SetBatteryVoltage(double voltage)
{
    std::lock_guard lock(m_mutex);
    m_batteryVoltage = voltage;
}

void Simulator::PressButton(size_t buttonIndex, double duration)
{
    std::lock_guard lock(m_mutex);
    if (buttonIndex >= m_buttons.size())
    {
        return;
    }

    Button &button = m_buttons[buttonIndex];
    const double releaseTime = GetTimeUnlocked() + duration;
    button.ReleaseTime = button.IsPressed ? std::max(button.ReleaseTime, releaseTime) : releaseTime;
    button.IsPressed = true;
}

void Simulator::SetCollisionsEnabled(bool isEnabled)
{
    std::lock_guard lock(m_mutex);
    m_areCollisionsEnabled = isEnabled;
    if (!isEnabled)
    {
        m_isColliding = false;
    }
}

bool Simulator::GetCollisionsEnabled() const
{
    std::lock_guard lock(m_mutex);
    return m_areCollisionsEnabled;
}

void Simulator::SetPose(const Pose &pose)
{
    std::lock_guard lock(m_mutex);
    m_pose = pose;
    StopUnlocked();
}

void Simulator::MoveToStart()
{
    std::lock_guard lock(m_mutex);
    MoveToStartUnlocked();
}

void Simulator::MoveToStartUnlocked()
{
    const Cell start = m_maze.GetStart();
    const double cell = m_config->Maze.CellWidth;
    const double halfWall = m_config->Maze.WallThickness / 2.0;

    // Directions are clockwise from north, headings counter-clockwise from east.
    const double heading = std::numbers::pi / 2.0 - static_cast<int>(m_maze.GetStartHeading()) * std::numbers::pi / 2.0;

    // Back up from the middle of the cell until the robot's back touches the wall behind it.
    const double backup = cell / 2.0 - halfWall - m_config->Robot.GetCenterToBack();

    m_pose.X = (start.X + 0.5) * cell - backup * std::round(std::cos(heading));
    m_pose.Y = (start.Y + 0.5) * cell - backup * std::round(std::sin(heading));
    m_pose.Heading = heading;
    StopUnlocked();
}

void Simulator::StopUnlocked()
{
    m_commandedLinearVelocity = 0.0;
    m_commandedAngularVelocity = 0.0;
    m_linearVelocity = 0.0;
    m_angularVelocity = 0.0;
    m_linearVelocityHistory.assign(kAccelerometerWindowSteps + 1, 0.0);
    m_forwardAcceleration = 0.0;
    m_isColliding = false;
}

} // namespace mms
