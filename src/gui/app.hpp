#pragma once

#include "../core/simulator.hpp"

#include <functional>

namespace mms::gui
{

/**
 * Open the simulator's window and run its loop until the window is closed or keepRunning returns false.
 * Must be called from the main thread.
 *
 * @return Whether the window could be created.
 */
bool RunApp(Simulator &simulator, const std::function<bool()> &keepRunning);

} // namespace mms::gui
