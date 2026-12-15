#pragma once

#include "new-maze-modal.hpp"

#include "../core/simulator.hpp"

#include <imgui.h>

#include <optional>
#include <string>
#include <vector>

namespace mms::gui
{

class MazePage final
{
  public:
    explicit MazePage(Simulator &simulator);

    const char *GetName() const
    {
        return "Maze";
    }

    void Present(bool *isOpen);

  private:
    enum class ViewMode
    {
        WholeMaze,
        FollowRobot,
    };

    // A wall, or the spot where one could be.
    struct WallSpot
    {
        Cell Location;
        Direction Side;
    };

    struct RobotPose
    {
        ImVec2 Position; // mm
        float Cos, Sin;  // Heading

        // Transform a point from the robot frame (+X forward, +Y left) to the world frame.
        ImVec2 ToWorld(ImVec2 point) const;
    };

    // Maps between world coordinates (mm, +Y up) and screen coordinates (pixels, +Y down).
    struct Viewport
    {
        ImVec2 ScreenCenter;
        ImVec2 WorldCenter;
        float PixelsPerMM;

        ImVec2 ToScreen(ImVec2 world) const;
        ImVec2 ToWorld(ImVec2 screen) const;
    };

    // Everything needed to draw a frame, read from the simulator once.
    struct Scene
    {
        std::shared_ptr<const Config> Configuration;
        SimulatorState State;
        std::vector<std::vector<IRBeamRay>> IRBeams; // Per sensor
        Maze CurrentMaze;
        RobotPose Pose;
        float CellWidth;
        float HalfWallThickness;
    };

    struct PoseField
    {
        float Value = 0.0f;
        bool IsEditing = false;
    };

    void PresentControls();
    void PresentFileControls();
    void PresentPoseControls();
    // Returns the new value if the user changed it.
    std::optional<float> PresentPoseField(const char *label, float currentValue, PoseField &field);

    void PresentView();

    Viewport MakeViewport(ImVec2 screenPosition, ImVec2 screenSize, const Scene &scene) const;

    static std::optional<WallSpot> FindEditableWall(const Scene &scene, ImVec2 worldPoint);

    // Draw a filled rectangle given in world coordinates.
    static void DrawRect(ImDrawList *drawList, const Viewport &viewport, ImVec2 min, ImVec2 max, ImU32 color);
    static void DrawMaze(ImDrawList *drawList, const Viewport &viewport, const Scene &scene);
    static void DrawWall(ImDrawList *drawList, const Viewport &viewport, const Scene &scene, const WallSpot &spot,
                         ImU32 color);
    static void DrawRobot(ImDrawList *drawList, const Viewport &viewport, const Scene &scene);
    static void DrawIRBeams(ImDrawList *drawList, const Viewport &viewport, const Scene &scene);

  private:
    Simulator &m_simulator;

    ViewMode m_viewMode = ViewMode::WholeMaze;
    float m_followViewCells; // Size of the follow view, in cells.

    PoseField m_xField, m_yField, m_headingField;

    NewMazeModal m_newMazeModal;

    std::string m_fileError;
};

} // namespace mms::gui
