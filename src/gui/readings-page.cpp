#include "readings-page.hpp"

#include "imgui-scoped.hpp"
#include "page-size.hpp"

#include <imgui.h>

#include <algorithm>
#include <cfloat>
#include <format>
#include <numbers>
#include <optional>
#include <string>

namespace mms::gui
{

static constexpr ImGuiTableFlags kTableFlags =
    ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchSame;

// A held button is pressed again every frame, so this only needs to be longer than a frame.
static constexpr double kButtonPressDuration = 0.1; // s
// Also extended every frame while the button is held, but long enough for a click to be noticed.
static constexpr double kHandWaveDuration = 0.2; // s

static constexpr double kRadiansToDegrees = 180.0 / std::numbers::pi;

static void PresentCell(const std::string &text)
{
    ImGui::TableNextColumn();
    ImGui::TextUnformatted(text.c_str());
}

ReadingsPage::ReadingsPage(Simulator &simulator) : m_simulator(simulator)
{
}

void ReadingsPage::Present(bool *isOpen)
{
    ImGui::SetNextWindowSize(PageSize(380, 480), ImGuiCond_FirstUseEver);

    auto scopedWindow = scoped::Window(GetName(), isOpen);
    if (!scopedWindow)
    {
        return;
    }

    const std::shared_ptr<const Config> config = m_simulator.GetConfig();
    const SimulatorState state = m_simulator.GetState();

    PresentIRSensorTable(*config, state);
    ImGui::Spacing();
    PresentSensorTable(*config, state);
    ImGui::Spacing();
    PresentButtons(*config);
    PresentHandButton(*config);
}

void ReadingsPage::PresentIRSensorTable(const Config &config, const SimulatorState &state)
{
    auto scopedTable = scoped::Table("IRSensors", 4, kTableFlags);
    if (!scopedTable)
    {
        return;
    }

    ImGui::TableSetupColumn("IR sensor");
    ImGui::TableSetupColumn("Reading");
    ImGui::TableSetupColumn("Distance");
    ImGui::TableSetupColumn("Emitter");
    ImGui::TableHeadersRow();

    // The state can be from an older configuration for a moment, if one was applied just now.
    const size_t count = std::min(config.Robot.IR.Sensors.size(), state.IRReadings.size());
    for (size_t i = 0; i < count; i++)
    {
        const std::optional<double> distance = state.IRHitDistances[i];

        ImGui::TableNextRow();
        PresentCell(config.Robot.IR.Sensors[i].Name);
        PresentCell(std::format("{:.3f}", state.IRReadings[i]));
        PresentCell(distance ? std::format("{:.1f} mm", *distance) : "-");
        PresentCell(state.IREmittersOn[i] ? "On" : "Off");
    }
}

void ReadingsPage::PresentSensorTable(const Config &config, const SimulatorState &state)
{
    auto scopedTable = scoped::Table("Sensors", 2, kTableFlags);
    if (!scopedTable)
    {
        return;
    }

    ImGui::TableSetupColumn("Sensor");
    ImGui::TableSetupColumn("Reading");
    ImGui::TableHeadersRow();

    auto PresentRow = [](const char *name, const std::string &reading) {
        ImGui::TableNextRow();
        PresentCell(name);
        PresentCell(reading);
    };

    // Adding 0 avoids displaying "-0.000".
    PresentRow("Velocity command", std::format("{:.3f} m/s, {:.1f} deg/s", state.CommandedLinearVelocity + 0.0,
                                               state.CommandedAngularVelocity * kRadiansToDegrees + 0.0));

    PresentRow("Left encoder", std::format("{} ticks", state.LeftEncoder));
    PresentRow("Right encoder", std::format("{} ticks", state.RightEncoder));

    PresentRow("Gyro yaw", std::format("{:.1f} deg/s", state.Gyro[2] * kRadiansToDegrees + 0.0));
    PresentRow("Accelerometer X", std::format("{:.3f} m/s^2", state.Accelerometer[0] + 0.0));
    PresentRow("Accelerometer Y", std::format("{:.3f} m/s^2", state.Accelerometer[1] + 0.0));

    // The battery voltage can be changed here.
    ImGui::TableNextRow();
    PresentCell("Battery");
    ImGui::TableNextColumn();
    {
        float voltage = static_cast<float>(state.BatteryVoltage);
        ImGui::SetNextItemWidth(-1.0f);
        if (ImGui::DragFloat("##Battery", &voltage, 0.01f, 0.0f, 100.0f, "%.2f V", ImGuiSliderFlags_AlwaysClamp))
        {
            m_simulator.SetBatteryVoltage(voltage);
        }
    }

    PresentRow("Buzzer", state.BuzzerFrequency > 0.0 ? std::format("{:.0f} Hz", state.BuzzerFrequency) : "Off");

    const size_t buttonCount = std::min(config.Robot.Buttons.size(), state.ButtonsPressed.size());
    for (size_t i = 0; i < buttonCount; i++)
    {
        const std::string name = std::format("Button {}", config.Robot.Buttons[i]);
        PresentRow(name.c_str(), state.ButtonsPressed[i] ? "Pressed" : "Released");
    }
}

void ReadingsPage::PresentButtons(const Config &config)
{
    const std::vector<std::string> &buttons = config.Robot.Buttons;
    if (buttons.empty())
    {
        return;
    }

    const float spacing = ImGui::GetStyle().ItemSpacing.x;
    const float width = (ImGui::GetContentRegionAvail().x + spacing) / static_cast<float>(buttons.size()) - spacing;

    for (size_t i = 0; i < buttons.size(); i++)
    {
        if (i > 0)
        {
            ImGui::SameLine();
        }

        const std::string label = std::format("Button {}", buttons[i]);
        ImGui::Button(label.c_str(), ImVec2(width, 0.0f));
        if (ImGui::IsItemActive())
        {
            m_simulator.PressButton(i, kButtonPressDuration);
        }
    }
}

void ReadingsPage::PresentHandButton(const Config &config)
{
    const bool canSeeHand = std::ranges::any_of(config.Robot.IR.Sensors, &IRSensorConfig::FacesForward);
    auto scopedDisabled = scoped::Disabled(!canSeeHand);

    ImGui::Button("Wave hand", ImVec2(-FLT_MIN, 0.0f));
    if (ImGui::IsItemActive())
    {
        m_simulator.WaveHand(kHandWaveDuration);
    }
    ImGui::SetItemTooltip("Hold a hand in front of the IR sensors that face forward.\n"
                          "They only see it while their emitters are on.");
}

} // namespace mms::gui
