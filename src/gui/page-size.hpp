#pragma once

#include <imgui.h>

namespace mms::gui
{

// A window's default size, given for the default font size and scaled with the current one.
inline ImVec2 PageSize(float width, float height)
{
    const float scale = ImGui::GetFontSize() / ImGui::GetStyle().FontSizeBase;
    return ImVec2(width * scale, height * scale);
}

} // namespace mms::gui
