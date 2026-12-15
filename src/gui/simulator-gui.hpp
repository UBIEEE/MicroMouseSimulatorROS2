#pragma once

#include "errors-page.hpp"
#include "maze-page.hpp"
#include "readings-page.hpp"

#include "../core/simulator.hpp"

#include <imgui.h>

#include <string>

namespace mms::gui
{

class SimulatorGUI final
{
  public:
    explicit SimulatorGUI(Simulator &simulator);

    void Present();

    bool ShouldQuit() const
    {
        return m_shouldQuit;
    }

  private:
    void SetUpDockspace();
    void PresentMenuBar();
    void PresentPages();
    void PresentErrorPopup();

    // Dock a window to the right side of the dockspace the first time it's ever opened.
    void DockNextWindowRight(const char *windowName) const;

  private:
    Simulator &m_simulator;

    ImGuiID m_dockspaceID = 0;

    MazePage m_mazePage;
    ReadingsPage m_readingsPage;
    ErrorsPage m_errorsPage;

    bool m_isMazePageOpen = true;
    bool m_isReadingsPageOpen = true;
    bool m_isErrorsPageOpen = false;

    std::string m_error;
    bool m_shouldQuit = false;
};

} // namespace mms::gui
