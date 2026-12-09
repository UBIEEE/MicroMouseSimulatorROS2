#include "new-maze-modal.hpp"

#include "imgui-scoped.hpp"

#include <imgui.h>

#include <algorithm>

namespace mms::gui
{

static constexpr const char *kTitle = "New Maze";

static constexpr int kMinSize = 2;
static constexpr int kMaxSize = Maze::kMaxSize;

static constexpr ImU32 kErrorColor = IM_COL32(230, 60, 60, 255);

void NewMazeModal::Open()
{
    m_options = Options();
    ImGui::OpenPopup(kTitle);
}

std::optional<Maze> NewMazeModal::Present()
{
    ImGui::SetNextWindowPos(ImGui::GetWindowViewport()->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));

    auto scopedPopup = scoped::PopupModal(kTitle, nullptr, ImGuiWindowFlags_AlwaysAutoResize);
    if (!scopedPopup)
    {
        return std::nullopt;
    }

    PresentOptions();

    ImGui::Separator();
    ImGui::TextUnformatted("This replaces the current maze, any unsaved changes will be lost.");

    const char *error = Validate();
    if (error)
    {
        auto scopedColor = scoped::StyleColor(ImGuiCol_Text, kErrorColor);
        ImGui::TextUnformatted(error);
    }

    std::optional<Maze> newMaze;
    {
        auto scopedDisabled = scoped::Disabled(error != nullptr);
        if (ImGui::Button("Create"))
        {
            const Cell goalMin{m_options.GoalBottomLeft[0], m_options.GoalBottomLeft[1]};
            const Cell goalMax{m_options.GoalTopRight[0], m_options.GoalTopRight[1]};
            if (auto maze = Maze::Create(m_options.Width, m_options.Height, GetStart(), goalMin, goalMax))
            {
                newMaze = std::move(*maze);
            }
            ImGui::CloseCurrentPopup();
        }
    }

    ImGui::SameLine();
    if (ImGui::Button("Cancel"))
    {
        ImGui::CloseCurrentPopup();
    }

    return newMaze;
}

void NewMazeModal::PresentOptions()
{
    const float itemWidth = 8 * ImGui::GetFontSize();

    ImGui::SeparatorText("Size (cells)");

    ImGui::SetNextItemWidth(itemWidth);
    ImGui::InputInt("Width", &m_options.Width);
    ImGui::SetNextItemWidth(itemWidth);
    ImGui::InputInt("Height", &m_options.Height);

    m_options.Width = std::clamp(m_options.Width, kMinSize, kMaxSize);
    m_options.Height = std::clamp(m_options.Height, kMinSize, kMaxSize);

    ImGui::SeparatorText("Start cell");

    if (ImGui::RadioButton("Bottom left", m_options.Start == StartLocation::BottomLeft))
    {
        m_options.Start = StartLocation::BottomLeft;
    }
    ImGui::SameLine();
    if (ImGui::RadioButton("Bottom right", m_options.Start == StartLocation::BottomRight))
    {
        m_options.Start = StartLocation::BottomRight;
    }

    ImGui::SeparatorText("Goal");

    ImGui::Checkbox("Center of the maze", &m_options.IsGoalCentered);
    UpdateGoal();

    {
        auto scopedDisabled = scoped::Disabled(m_options.IsGoalCentered);

        ImGui::SetNextItemWidth(itemWidth);
        ImGui::InputInt2("Bottom left cell (X, Y)", m_options.GoalBottomLeft);
        ImGui::SetNextItemWidth(itemWidth);
        ImGui::InputInt2("Top right cell (X, Y)", m_options.GoalTopRight);
    }
    UpdateGoal();

    ImGui::TextDisabled("(0, 0) is the maze's bottom left cell.");
}

void NewMazeModal::UpdateGoal()
{
    const int size[2] = {m_options.Width, m_options.Height};

    for (int i = 0; i < 2; i++)
    {
        int &min = m_options.GoalBottomLeft[i];
        int &max = m_options.GoalTopRight[i];

        if (m_options.IsGoalCentered)
        {
            // Two cells if the size is even, or one if it's odd.
            min = (size[i] - 1) / 2;
            max = size[i] / 2;
        }

        min = std::clamp(min, 0, size[i] - 1);
        max = std::clamp(max, 0, size[i] - 1);
    }
}

Cell NewMazeModal::GetStart() const
{
    return Cell{m_options.Start == StartLocation::BottomLeft ? 0 : m_options.Width - 1, 0};
}

const char *NewMazeModal::Validate() const
{
    const int *min = m_options.GoalBottomLeft;
    const int *max = m_options.GoalTopRight;
    if (min[0] > max[0] || min[1] > max[1])
    {
        return "The goal's top right cell can't be left of or below its bottom left cell.";
    }

    // A maze file can't mark a cell as both.
    const Cell start = GetStart();
    if (start.X >= min[0] && start.X <= max[0] && start.Y >= min[1] && start.Y <= max[1])
    {
        return "The goal can't contain the start cell.";
    }

    return nullptr;
}

} // namespace mms::gui
