#pragma once

#include "../core/simulator.hpp"

namespace mms::gui
{

// Turns the simulated hardware errors on and off, and edits them.
class ErrorsPage final
{
  public:
    explicit ErrorsPage(Simulator &simulator);

    const char *GetName() const
    {
        return "Errors";
    }

    void Present(bool *isOpen);

  private:
    // These return whether the user changed anything.
    static bool PresentIMUErrors(ErrorConfig &errors);
    static bool PresentWheelErrors(ErrorConfig &errors);
    static bool PresentIRErrors(ErrorConfig &errors, const Config &config);

  private:
    Simulator &m_simulator;
};

} // namespace mms::gui
