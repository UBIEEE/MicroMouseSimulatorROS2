#include "errors-page.hpp"

#include "imgui-scoped.hpp"
#include "page-size.hpp"

#include <imgui.h>

#include <algorithm>
#include <array>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace mms::gui
{

// An actual / configured ratio.
static constexpr double kMinScale = 0.5;
static constexpr double kMaxScale = 2.0;

static bool DragValues(const char *label, double *values, int count, float speed, double min, double max,
                       const char *format)
{
    return ImGui::DragScalarN(label, ImGuiDataType_Double, values, count, speed, &min, &max, format,
                              ImGuiSliderFlags_AlwaysClamp);
}

static bool DragValue(const char *label, double &value, float speed, double min, double max, const char *format)
{
    return DragValues(label, &value, 1, speed, min, max, format);
}

static bool DragAxes(const char *label, std::array<double, 3> &axes, float speed, double limit, const char *format)
{
    const bool wasChanged = DragValues(label, axes.data(), static_cast<int>(axes.size()), speed, -limit, limit, format);
    ImGui::SetItemTooltip("X (forward), Y (left), Z (up)");
    return wasChanged;
}

static bool DragScale(const char *label, double &scale)
{
    return DragValue(label, scale, 0.0005f, kMinScale, kMaxScale, "x %.3f");
}

ErrorsPage::ErrorsPage(Simulator &simulator) : m_simulator(simulator)
{
}

void ErrorsPage::Present(bool *isOpen)
{
    ImGui::SetNextWindowSize(PageSize(420, 520), ImGuiCond_FirstUseEver);

    auto scopedWindow = scoped::Window(GetName(), isOpen);
    if (!scopedWindow)
    {
        return;
    }

    const std::shared_ptr<const Config> config = m_simulator.GetConfig();
    ErrorConfig errors = m_simulator.GetErrors();

    bool wasChanged = ImGui::Checkbox("Simulate hardware errors", &errors.Enabled);

    ImGui::SameLine();
    if (ImGui::Button("Reset"))
    {
        const bool isEnabled = errors.Enabled;
        errors = config->Errors;
        errors.Enabled = isEnabled;
        wasChanged = true;
    }
    ImGui::SetItemTooltip("Go back to the configuration's values");

    {
        auto scopedDisabled = scoped::Disabled(!errors.Enabled);
        ImGui::PushItemWidth(ImGui::GetContentRegionAvail().x * 0.55f);

        wasChanged |= PresentIMUErrors(errors);
        wasChanged |= PresentWheelErrors(errors);
        wasChanged |= PresentIRErrors(errors, *config);

        ImGui::SeparatorText("Noise");
        if (ImGui::InputInt("Seed", &errors.Seed))
        {
            errors.Seed = std::max(errors.Seed, 0);
            wasChanged = true;
        }

        ImGui::PopItemWidth();
    }

    if (wasChanged)
    {
        m_simulator.SetErrors(errors);
    }
}

bool ErrorsPage::PresentIMUErrors(ErrorConfig &errors)
{
    bool wasChanged = false;

    ImGui::SeparatorText("IMU");
    wasChanged |= DragAxes("Gyro bias (deg/s)", errors.GyroBias, 0.01f, 50.0, "%.2f");
    wasChanged |= DragValue("Gyro noise", errors.GyroNoise, 0.005f, 0.0, 50.0, "%.3f deg/s");
    wasChanged |= DragScale("Gyro scale", errors.GyroScale);
    ImGui::SetItemTooltip("Measured / actual yaw rate");
    wasChanged |= DragAxes("Accel. bias (m/s^2)", errors.AccelerometerBias, 0.005f, 10.0, "%.2f");
    wasChanged |= DragValue("Accel. noise", errors.AccelerometerNoise, 0.001f, 0.0, 10.0, "%.3f m/s^2");

    return wasChanged;
}

bool ErrorsPage::PresentWheelErrors(ErrorConfig &errors)
{
    bool wasChanged = false;

    ImGui::SeparatorText("Wheels");
    wasChanged |= DragScale("Left diameter", errors.LeftWheelDiameterScale);
    ImGui::SetItemTooltip("Actual / configured diameter of the left wheel");
    wasChanged |= DragScale("Right diameter", errors.RightWheelDiameterScale);
    ImGui::SetItemTooltip("Actual / configured diameter of the right wheel");
    wasChanged |= DragScale("Track width", errors.TrackWidthScale);
    ImGui::SetItemTooltip("Effective / configured distance between the wheels.\n"
                          "Above 1, the robot turns less than its encoders say.");
    wasChanged |= DragValue("Slip", errors.SlipPerAcceleration, 0.0001f, 0.0, 0.1, "%.4f per m/s^2");
    ImGui::SetItemTooltip("How much faster the wheels turn than the robot moves, for each m/s^2 that it accelerates");

    return wasChanged;
}

bool ErrorsPage::PresentIRErrors(ErrorConfig &errors, const Config &config)
{
    bool wasChanged = false;

    ImGui::SeparatorText("IR sensors");
    const std::vector<IRSensorConfig> &sensors = config.Robot.IR.Sensors;
    for (size_t i = 0; i < sensors.size(); i++)
    {
        double gain = errors.GetIRGain(i);
        if (DragScale(("Gain " + sensors[i].Name).c_str(), gain))
        {
            // Give each sensor its own gain, in case there were fewer (see ErrorConfig::IRGain).
            std::vector<double> gains;
            for (size_t j = 0; j < sensors.size(); j++)
            {
                gains.push_back(errors.GetIRGain(j));
            }
            gains[i] = gain;
            errors.IRGain = std::move(gains);
            wasChanged = true;
        }
    }
    wasChanged |= DragValue("Ambient light", errors.IRAmbient, 0.001f, 0.0, 1.0, "%.3f");
    ImGui::SetItemTooltip("Added to every reading, even while the emitter is off");
    wasChanged |= DragValue("Reading noise", errors.IRNoise, 0.0005f, 0.0, 1.0, "%.4f");

    return wasChanged;
}

} // namespace mms::gui
