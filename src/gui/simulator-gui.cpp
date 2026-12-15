#include "simulator-gui.hpp"

#include "file-dialog.hpp"
#include "imgui-scoped.hpp"

#include <imgui_internal.h>

#include <format>

namespace mms::gui
{

static constexpr float kRightDockWidth = 0.3f;
static constexpr const char *kErrorPopupTitle = "Error";

SimulatorGUI::SimulatorGUI(Simulator &simulator)
    : m_simulator(simulator), m_mazePage(simulator), m_readingsPage(simulator), m_errorsPage(simulator)
{
}

void SimulatorGUI::SetUpDockspace()
{
    m_dockspaceID = ImGui::GetID("DockSpace");

    const bool wasDockspaceCreated = (ImGui::DockBuilderGetNode(m_dockspaceID) != nullptr);

    ImGui::DockSpace(m_dockspaceID, ImVec2(0.0f, 0.0f), ImGuiDockNodeFlags_None);

    if (!wasDockspaceCreated)
    {
        ImGui::DockBuilderAddNode(m_dockspaceID, ImGuiDockNodeFlags_DockSpace);
        ImGui::DockBuilderSetNodeSize(m_dockspaceID, ImGui::GetMainViewport()->Size);
    }
}

void SimulatorGUI::PresentMenuBar()
{
    auto scopedMenuBar = scoped::MainMenuBar();
    if (!scopedMenuBar)
    {
        return;
    }

    if (auto scopedMenu = scoped::Menu("File"))
    {
        if (ImGui::MenuItem("Load Configuration..."))
        {
            if (std::optional<std::filesystem::path> path = OpenFileDialog(FileType::Config))
            {
                if (auto result = m_simulator.LoadConfig(*path); !result)
                {
                    m_error = std::format("Failed to load the configuration.\n\n{}", result.error());
                }
            }
        }

        ImGui::Separator();
        if (ImGui::MenuItem("Quit"))
        {
            m_shouldQuit = true;
        }
    }

    if (auto scopedMenu = scoped::Menu("Pages"))
    {
        ImGui::MenuItem(m_mazePage.GetName(), nullptr, &m_isMazePageOpen);
        ImGui::MenuItem(m_readingsPage.GetName(), nullptr, &m_isReadingsPageOpen);
        ImGui::MenuItem(m_errorsPage.GetName(), nullptr, &m_isErrorsPageOpen);
    }
}

void SimulatorGUI::PresentPages()
{
    if (m_isMazePageOpen)
    {
        ImGui::SetNextWindowDockID(m_dockspaceID, ImGuiCond_FirstUseEver);
        m_mazePage.Present(&m_isMazePageOpen);
    }

    if (m_isReadingsPageOpen)
    {
        DockNextWindowRight(m_readingsPage.GetName());
        m_readingsPage.Present(&m_isReadingsPageOpen);
    }

    if (m_isErrorsPageOpen)
    {
        // As a tab next to the readings, to leave room for the maze.
        const ImGuiWindow *readings = ImGui::FindWindowByName(m_readingsPage.GetName());
        if (readings && readings->DockId != 0)
        {
            ImGui::SetNextWindowDockID(readings->DockId, ImGuiCond_FirstUseEver);
        }
        else
        {
            DockNextWindowRight(m_errorsPage.GetName());
        }
        m_errorsPage.Present(&m_isErrorsPageOpen);
    }
}

void SimulatorGUI::PresentErrorPopup()
{
    if (!m_error.empty() && !ImGui::IsPopupOpen(kErrorPopupTitle))
    {
        ImGui::OpenPopup(kErrorPopupTitle);
    }

    ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    auto scopedPopup = scoped::PopupModal(kErrorPopupTitle, nullptr, ImGuiWindowFlags_AlwaysAutoResize);
    if (!scopedPopup)
    {
        return;
    }

    ImGui::TextUnformatted(m_error.c_str());
    if (ImGui::Button("OK"))
    {
        m_error.clear();
        ImGui::CloseCurrentPopup();
    }
}

void SimulatorGUI::DockNextWindowRight(const char *windowName) const
{
    const bool wasOpenedBefore =
        ImGui::FindWindowByName(windowName) || ImGui::FindWindowSettingsByID(ImHashStr(windowName));
    if (wasOpenedBefore)
    {
        return;
    }

    const ImGuiDockNode *node = ImGui::DockBuilderGetCentralNode(m_dockspaceID);
    if (!node)
    {
        // The central node isn't set during the first frame of a new dockspace.
        node = ImGui::DockBuilderGetNode(m_dockspaceID);
    }

    if (node && node->IsLeafNode())
    {
        const ImGuiID rightNodeID =
            ImGui::DockBuilderSplitNode(node->ID, ImGuiDir_Right, kRightDockWidth, nullptr, nullptr);
        ImGui::SetNextWindowDockID(rightNodeID);
    }
}

void SimulatorGUI::Present()
{
    SetUpDockspace();
    PresentMenuBar();
    PresentPages();
    PresentErrorPopup();
}

} // namespace mms::gui
