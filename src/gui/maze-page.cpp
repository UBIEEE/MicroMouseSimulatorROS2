#include "maze-page.hpp"

#include "file-dialog.hpp"
#include "imgui-scoped.hpp"
#include "page-size.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <format>
#include <numbers>
#include <vector>

namespace mms::gui
{

static constexpr float kWallClickDistance = 0.25f; // Fraction of a cell
static constexpr float kMazeMargin = 0.1f;         // Fraction of a cell
static constexpr float kDefaultFollowViewCells = 3.0f;
static constexpr float kMinFollowViewCells = 1.0f;
static constexpr float kMaxFollowViewCells = 16.0f;

static constexpr ImU32 kFloorColor = IM_COL32(40, 40, 44, 255);
static constexpr ImU32 kGoalColor = IM_COL32(46, 46, 51, 255);
static constexpr ImU32 kStartColor = IM_COL32(46, 46, 51, 255);
static constexpr ImU32 kWallColor = IM_COL32(215, 40, 40, 255);
static constexpr ImU32 kPostColor = IM_COL32(255, 255, 255, 255);
static constexpr ImU32 kHoveredWallColor = IM_COL32(165, 20, 20, 180);
static constexpr ImU32 kRobotColor = IM_COL32(0, 80, 255, 255);
static constexpr ImU32 kCollidingRobotColor = IM_COL32(255, 80, 220, 255);
static constexpr ImU32 kIRHitColor = IM_COL32(255, 220, 80, 255);
static constexpr ImU32 kIRMissColor = IM_COL32(255, 220, 80, 110);
static constexpr float kMinIRRayAlpha = 0.15f; // For the weakest rays of a beam.
static constexpr ImU32 kErrorColor = IM_COL32(230, 60, 60, 255);

static constexpr float kRadiansToDegrees = 180.0f / std::numbers::pi_v<float>;

MazePage::MazePage(Simulator &simulator) : m_simulator(simulator), m_followViewCells(kDefaultFollowViewCells)
{
}

void MazePage::Present(bool *isOpen)
{
    ImGui::SetNextWindowSize(PageSize(720, 800), ImGuiCond_FirstUseEver);

    auto scopedWindow =
        scoped::Window(GetName(), isOpen, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    if (!scopedWindow)
    {
        return;
    }

    PresentControls();
    PresentView();
}

//
// Controls
//

void MazePage::PresentControls()
{
    PresentFileControls();

    ImGui::SameLine(0.0f, 2 * ImGui::GetFontSize());
    if (ImGui::RadioButton("Whole maze", m_viewMode == ViewMode::WholeMaze))
    {
        m_viewMode = ViewMode::WholeMaze;
    }
    ImGui::SameLine();
    if (ImGui::RadioButton("Follow robot", m_viewMode == ViewMode::FollowRobot))
    {
        m_viewMode = ViewMode::FollowRobot;
    }

    ImGui::SameLine(0.0f, 2 * ImGui::GetFontSize());
    bool areCollisionsEnabled = m_simulator.GetCollisionsEnabled();
    if (ImGui::Checkbox("Collisions", &areCollisionsEnabled))
    {
        m_simulator.SetCollisionsEnabled(areCollisionsEnabled);
    }

    PresentPoseControls();

    if (!m_fileError.empty())
    {
        auto scopedColor = scoped::StyleColor(ImGuiCol_Text, kErrorColor);
        ImGui::TextUnformatted(m_fileError.c_str());
    }
}

void MazePage::PresentFileControls()
{
    if (ImGui::Button("New Maze"))
    {
        m_newMazeModal.Open();
    }
    if (std::optional<Maze> newMaze = m_newMazeModal.Present())
    {
        m_fileError.clear();
        m_simulator.SetMaze(*newMaze);
    }

    ImGui::SameLine();
    if (ImGui::Button("Load Maze"))
    {
        if (std::optional<std::filesystem::path> path = OpenFileDialog(FileType::Maze))
        {
            m_fileError.clear();
            if (auto result = m_simulator.LoadMaze(*path); !result)
            {
                m_fileError = std::format("Failed to load maze: {}", result.error());
            }
        }
    }

    ImGui::SameLine();
    if (ImGui::Button("Save Maze"))
    {
        if (std::optional<std::filesystem::path> path = SaveFileDialog(FileType::Maze))
        {
            m_fileError.clear();
            if (auto result = m_simulator.SaveMaze(*path); !result)
            {
                m_fileError = std::format("Failed to save maze: {}", result.error());
            }
        }
    }
}

void MazePage::PresentPoseControls()
{
    const Pose pose = m_simulator.GetState().RobotPose;
    const float heading = std::remainder(static_cast<float>(pose.Heading), 2 * std::numbers::pi_v<float>);

    const std::optional<float> newX = PresentPoseField("X", static_cast<float>(pose.X), m_xField);
    ImGui::SameLine();
    const std::optional<float> newY = PresentPoseField("Y", static_cast<float>(pose.Y), m_yField);
    ImGui::SameLine();
    const std::optional<float> newHeading = PresentPoseField("Heading", heading * kRadiansToDegrees, m_headingField);

    if (newX || newY || newHeading)
    {
        const Maze maze = m_simulator.GetMaze();
        const float cellWidth = static_cast<float>(m_simulator.GetConfig()->Maze.CellWidth);
        const float x = std::clamp(newX.value_or(static_cast<float>(pose.X)), 0.0f, maze.GetWidth() * cellWidth);
        const float y = std::clamp(newY.value_or(static_cast<float>(pose.Y)), 0.0f, maze.GetHeight() * cellWidth);

        m_simulator.SetPose(Pose{
            .X = x,
            .Y = y,
            .Heading = newHeading ? *newHeading / kRadiansToDegrees : pose.Heading,
        });
    }

    ImGui::SameLine();
    if (ImGui::Button("Reset to start"))
    {
        m_simulator.MoveToStart();
    }
}

std::optional<float> MazePage::PresentPoseField(const char *label, float currentValue, PoseField &field)
{
    if (!field.IsEditing) // Make the value not change while editing.
    {
        field.Value = std::round(currentValue * 10.0f) / 10.0f + 0.0f;
    }

    ImGui::SetNextItemWidth(5 * ImGui::GetFontSize());
    const bool wasChanged = ImGui::InputFloat(label, &field.Value, 0.0f, 0.0f, "%.1f");
    field.IsEditing = ImGui::IsItemActive();

    if (!wasChanged || !std::isfinite(field.Value))
    {
        return std::nullopt;
    }
    return field.Value;
}

//
// View
//

ImVec2 MazePage::RobotPose::ToWorld(ImVec2 point) const
{
    return ImVec2(Position.x + point.x * Cos - point.y * Sin, Position.y + point.x * Sin + point.y * Cos);
}

ImVec2 MazePage::Viewport::ToScreen(ImVec2 world) const
{
    return ImVec2(ScreenCenter.x + (world.x - WorldCenter.x) * PixelsPerMM,
                  ScreenCenter.y - (world.y - WorldCenter.y) * PixelsPerMM);
}

ImVec2 MazePage::Viewport::ToWorld(ImVec2 screen) const
{
    return ImVec2(WorldCenter.x + (screen.x - ScreenCenter.x) / PixelsPerMM,
                  WorldCenter.y - (screen.y - ScreenCenter.y) / PixelsPerMM);
}

void MazePage::PresentView()
{
    const ImVec2 position = ImGui::GetCursorScreenPos();
    const ImVec2 size = ImGui::GetContentRegionAvail();
    if (size.x < 1.0f || size.y < 1.0f)
    {
        return;
    }

    const bool wasClicked = ImGui::InvisibleButton("View", size);
    const bool isHovered = ImGui::IsItemHovered();

    const ImGuiIO &io = ImGui::GetIO();
    if (isHovered && m_viewMode == ViewMode::FollowRobot)
    {
        m_followViewCells =
            std::clamp(m_followViewCells * std::pow(0.9f, io.MouseWheel), kMinFollowViewCells, kMaxFollowViewCells);
    }

    std::shared_ptr<const Config> config = m_simulator.GetConfig();
    SimulatorState state = m_simulator.GetState();
    const Pose pose = state.RobotPose;

    Scene scene{
        .Configuration = config,
        .State = std::move(state),
        .IRBeams = m_simulator.GetIRBeams(),
        .CurrentMaze = m_simulator.GetMaze(),
        .Pose =
            RobotPose{
                .Position = ImVec2(static_cast<float>(pose.X), static_cast<float>(pose.Y)),
                .Cos = static_cast<float>(std::cos(pose.Heading)),
                .Sin = static_cast<float>(std::sin(pose.Heading)),
            },
        .CellWidth = static_cast<float>(config->Maze.CellWidth),
        .HalfWallThickness = static_cast<float>(config->Maze.WallThickness / 2.0),
    };

    const Viewport viewport = MakeViewport(position, size, scene);

    std::optional<WallSpot> hoveredWall;
    if (isHovered)
    {
        hoveredWall = FindEditableWall(scene, viewport.ToWorld(io.MousePos));
    }

    if (wasClicked && hoveredWall)
    {
        const bool isPresent = !scene.CurrentMaze.IsWall(hoveredWall->Location, hoveredWall->Side);
        m_simulator.SetMazeWall(hoveredWall->Location, hoveredWall->Side, isPresent);
        scene.CurrentMaze.SetWall(hoveredWall->Location, hoveredWall->Side, isPresent);
    }

    const ImVec2 bottomRight(position.x + size.x, position.y + size.y);
    auto scopedClipRect = scoped::ClipRect(position, bottomRight, true);
    ImDrawList *drawList = ImGui::GetWindowDrawList();

    DrawMaze(drawList, viewport, scene);
    if (hoveredWall)
    {
        DrawWall(drawList, viewport, scene, *hoveredWall, kHoveredWallColor);
    }
    DrawRobot(drawList, viewport, scene);
    DrawIRBeams(drawList, viewport, scene);
}

MazePage::Viewport MazePage::MakeViewport(ImVec2 screenPosition, ImVec2 screenSize, const Scene &scene) const
{
    Viewport viewport;
    viewport.ScreenCenter = ImVec2(screenPosition.x + screenSize.x / 2, screenPosition.y + screenSize.y / 2);

    if (m_viewMode == ViewMode::FollowRobot)
    {
        viewport.WorldCenter = scene.Pose.Position;
        viewport.PixelsPerMM = std::min(screenSize.x, screenSize.y) / (m_followViewCells * scene.CellWidth);
    }
    else
    {
        const float mazeWidth = scene.CurrentMaze.GetWidth() * scene.CellWidth;
        const float mazeHeight = scene.CurrentMaze.GetHeight() * scene.CellWidth;
        const float margin = kMazeMargin * scene.CellWidth;

        viewport.WorldCenter = ImVec2(mazeWidth / 2, mazeHeight / 2);
        viewport.PixelsPerMM = std::min(screenSize.x / (mazeWidth + 2 * margin), screenSize.y / (mazeHeight + 2 * margin));
    }

    return viewport;
}

std::optional<MazePage::WallSpot> MazePage::FindEditableWall(const Scene &scene, ImVec2 worldPoint)
{
    const Maze &maze = scene.CurrentMaze;
    const float cellWidth = scene.CellWidth;

    const float cellX = std::floor(worldPoint.x / cellWidth);
    const float cellY = std::floor(worldPoint.y / cellWidth);
    if (cellX < 0 || cellX >= maze.GetWidth() || cellY < 0 || cellY >= maze.GetHeight())
    {
        return std::nullopt;
    }

    const float xInCell = worldPoint.x - cellX * cellWidth;
    const float yInCell = worldPoint.y - cellY * cellWidth;

    // Ignore posts, it'd be unclear which of the walls connected to it should be picked.
    if (std::min(xInCell, cellWidth - xInCell) < scene.HalfWallThickness &&
        std::min(yInCell, cellWidth - yInCell) < scene.HalfWallThickness)
    {
        return std::nullopt;
    }

    // Find the closest side of the cell.

    Direction direction = Direction::West;
    float distance = xInCell;

    auto CheckSide = [&](Direction otherDirection, float otherDistance) {
        if (otherDistance < distance)
        {
            direction = otherDirection;
            distance = otherDistance;
        }
    };
    CheckSide(Direction::East, cellWidth - xInCell);
    CheckSide(Direction::South, yInCell);
    CheckSide(Direction::North, cellWidth - yInCell);

    const Cell cell{static_cast<int>(cellX), static_cast<int>(cellY)};
    if (distance > kWallClickDistance * cellWidth || maze.IsOuterWall(cell, direction))
    {
        return std::nullopt;
    }

    return WallSpot{.Location = cell, .Side = direction};
}

//
// Drawing
//

void MazePage::DrawRect(ImDrawList *drawList, const Viewport &viewport, ImVec2 min, ImVec2 max, ImU32 color)
{
    // Y is flipped in screen coordinates.
    drawList->AddRectFilled(viewport.ToScreen(ImVec2(min.x, max.y)), viewport.ToScreen(ImVec2(max.x, min.y)), color);
}

void MazePage::DrawMaze(ImDrawList *drawList, const Viewport &viewport, const Scene &scene)
{
    const Maze &maze = scene.CurrentMaze;
    const int width = maze.GetWidth();
    const int height = maze.GetHeight();
    const float cellWidth = scene.CellWidth;
    const float halfWall = scene.HalfWallThickness;

    auto DrawCell = [&](Cell cell, ImU32 color) {
        DrawRect(drawList, viewport, ImVec2(cell.X * cellWidth, cell.Y * cellWidth),
                 ImVec2((cell.X + 1) * cellWidth, (cell.Y + 1) * cellWidth), color);
    };

    DrawRect(drawList, viewport, ImVec2(0.0f, 0.0f), ImVec2(width * cellWidth, height * cellWidth), kFloorColor);
    for (int y = 0; y < height; y++)
    {
        for (int x = 0; x < width; x++)
        {
            if (maze.IsGoal({x, y}))
            {
                DrawCell({x, y}, kGoalColor);
            }
        }
    }
    DrawCell(maze.GetStart(), kStartColor);

    for (int y = 0; y < height; y++)
    {
        for (int x = 0; x < width; x++)
        {
            const Cell cell{x, y};

            // Neighboring cells share walls, so only the last row/column need to draw their north/east walls.
            auto DrawIfWall = [&](Direction direction) {
                if (maze.IsWall(cell, direction))
                {
                    DrawWall(drawList, viewport, scene, WallSpot{cell, direction}, kWallColor);
                }
            };
            DrawIfWall(Direction::South);
            DrawIfWall(Direction::West);
            if (y == height - 1)
            {
                DrawIfWall(Direction::North);
            }
            if (x == width - 1)
            {
                DrawIfWall(Direction::East);
            }
        }
    }

    for (int y = 0; y <= height; y++)
    {
        for (int x = 0; x <= width; x++)
        {
            DrawRect(drawList, viewport, ImVec2(x * cellWidth - halfWall, y * cellWidth - halfWall),
                     ImVec2(x * cellWidth + halfWall, y * cellWidth + halfWall), kPostColor);
        }
    }
}

void MazePage::DrawWall(ImDrawList *drawList, const Viewport &viewport, const Scene &scene, const WallSpot &spot,
                        ImU32 color)
{
    const float cellWidth = scene.CellWidth;
    const float halfWall = scene.HalfWallThickness;

    float minX = spot.Location.X * cellWidth;
    float minY = spot.Location.Y * cellWidth;
    float maxX = minX + cellWidth;
    float maxY = minY + cellWidth;

    switch (spot.Side)
    {
    case Direction::North:
        minY = maxY;
        break;
    case Direction::East:
        minX = maxX;
        break;
    case Direction::South:
        maxY = minY;
        break;
    case Direction::West:
        maxX = minX;
        break;
    }

    DrawRect(drawList, viewport, ImVec2(minX - halfWall, minY - halfWall), ImVec2(maxX + halfWall, maxY + halfWall),
             color);
}

void MazePage::DrawRobot(ImDrawList *drawList, const Viewport &viewport, const Scene &scene)
{
    const std::vector<Point> &outline = scene.Configuration->Robot.Outline;

    std::vector<ImVec2> points;
    points.reserve(outline.size());
    for (const Point &point : outline)
    {
        const ImVec2 robotPoint(static_cast<float>(point.X), static_cast<float>(point.Y));
        points.push_back(viewport.ToScreen(scene.Pose.ToWorld(robotPoint)));
    }

    drawList->AddConcavePolyFilled(points.data(), static_cast<int>(points.size()),
                                   scene.State.IsColliding ? kCollidingRobotColor : kRobotColor);
}

void MazePage::DrawIRBeams(ImDrawList *drawList, const Viewport &viewport, const Scene &scene)
{
    const IRConfig &ir = scene.Configuration->Robot.IR;

    // These can be from different configurations for a moment, if one was applied just now.
    const size_t count = std::min({ir.Sensors.size(), scene.IRBeams.size(), scene.State.IRHitDistances.size()});
    for (size_t i = 0; i < count; i++)
    {
        std::vector<IRBeamRay> rays = scene.IRBeams[i];
        if (rays.empty())
        {
            continue;
        }

        const IRSensorConfig &sensor = ir.Sensors[i];
        const ImVec2 start(static_cast<float>(sensor.Position.X), static_cast<float>(sensor.Position.Y));
        const ImVec2 screenStart = viewport.ToScreen(scene.Pose.ToWorld(start));

        const float axisAngle = static_cast<float>(sensor.Angle) / kRadiansToDegrees;
        auto GetScreenEnd = [&](double rayAngle, double rayLength) {
            const float angle = axisAngle + static_cast<float>(rayAngle);
            const float length = static_cast<float>(rayLength);
            return viewport.ToScreen(
                scene.Pose.ToWorld(ImVec2(start.x + length * std::cos(angle), start.y + length * std::sin(angle))));
        };

        // Each ray is as bright as the light it carries, weakest first so that the strong ones near the axis are drawn
        // over them. The weakest still show faintly, so the beam's width does.
        std::ranges::sort(rays, {}, &IRBeamRay::Strength);
        for (const IRBeamRay &ray : rays)
        {
            const ImVec2 screenEnd = GetScreenEnd(ray.Angle, ray.HitDistance.value_or(ir.MaxRange));

            ImVec4 color = ImGui::ColorConvertU32ToFloat4(ray.HitDistance ? kIRHitColor : kIRMissColor);
            color.w *= kMinIRRayAlpha + (1.0f - kMinIRRayAlpha) * static_cast<float>(ray.Strength);
            const ImU32 rayColor = ImGui::ColorConvertFloat4ToU32(color);

            drawList->AddLine(screenStart, screenEnd, rayColor, 1.0f);
            if (ray.HitDistance)
            {
                drawList->AddCircleFilled(screenEnd, 1.5f, rayColor);
            }
        }

        // Where the axis meets a wall.
        if (const std::optional<double> hitDistance = scene.State.IRHitDistances[i])
        {
            drawList->AddCircleFilled(GetScreenEnd(0.0, *hitDistance), 3.0f, kIRHitColor);
        }
    }
}

} // namespace mms::gui
