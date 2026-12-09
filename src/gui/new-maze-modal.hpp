#pragma once

#include "../core/maze.hpp"

#include <optional>

namespace mms::gui
{

class NewMazeModal final
{
  public:
    void Open();
    std::optional<Maze> Present();

  private:
    enum class StartLocation
    {
        BottomLeft,
        BottomRight,
    };

    struct Options
    {
        int Width = 16, Height = 16;
        StartLocation Start = StartLocation::BottomLeft;

        bool IsGoalCentered = true;
        int GoalBottomLeft[2] = {}; // X, Y
        int GoalTopRight[2] = {};   // X, Y
    };

    void PresentOptions();
    void UpdateGoal();

    Cell GetStart() const;
    const char *Validate() const;

  private:
    Options m_options;
};

} // namespace mms::gui
