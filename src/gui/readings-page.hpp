#pragma once

#include "../core/simulator.hpp"

namespace mms::gui
{

class ReadingsPage final
{
  public:
    explicit ReadingsPage(Simulator &simulator);

    const char *GetName() const
    {
        return "Readings";
    }

    void Present(bool *isOpen);

  private:
    void PresentIRSensorTable(const Config &config, const SimulatorState &state);
    void PresentSensorTable(const Config &config, const SimulatorState &state);
    void PresentButtons(const Config &config);
    void PresentHandButton(const Config &config);

  private:
    Simulator &m_simulator;
};

} // namespace mms::gui
