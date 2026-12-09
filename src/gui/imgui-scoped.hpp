#pragma once

#include <imgui.h>

// RAII wrappers for ImGui's Begin/End and Push/Pop pairs. Those that can fail convert to bool, like the call they wrap.
namespace mms::gui::scoped
{

class NonCopyable
{
  public:
    NonCopyable() = default;
    NonCopyable(const NonCopyable &) = delete;
    NonCopyable &operator=(const NonCopyable &) = delete;
};

class Window final : NonCopyable
{
  public:
    explicit Window(const char *name, bool *isOpen = nullptr, ImGuiWindowFlags flags = 0)
        : m_isVisible(ImGui::Begin(name, isOpen, flags))
    {
    }
    ~Window()
    {
        ImGui::End(); // Always, unlike the others.
    }
    explicit operator bool() const
    {
        return m_isVisible;
    }

  private:
    bool m_isVisible;
};

class Table final : NonCopyable
{
  public:
    Table(const char *id, int columns, ImGuiTableFlags flags = 0) : m_isVisible(ImGui::BeginTable(id, columns, flags))
    {
    }
    ~Table()
    {
        if (m_isVisible)
        {
            ImGui::EndTable();
        }
    }
    explicit operator bool() const
    {
        return m_isVisible;
    }

  private:
    bool m_isVisible;
};

class PopupModal final : NonCopyable
{
  public:
    explicit PopupModal(const char *name, bool *isOpen = nullptr, ImGuiWindowFlags flags = 0)
        : m_isOpen(ImGui::BeginPopupModal(name, isOpen, flags))
    {
    }
    ~PopupModal()
    {
        if (m_isOpen)
        {
            ImGui::EndPopup();
        }
    }
    explicit operator bool() const
    {
        return m_isOpen;
    }

  private:
    bool m_isOpen;
};

class MainMenuBar final : NonCopyable
{
  public:
    MainMenuBar() : m_isOpen(ImGui::BeginMainMenuBar())
    {
    }
    ~MainMenuBar()
    {
        if (m_isOpen)
        {
            ImGui::EndMainMenuBar();
        }
    }
    explicit operator bool() const
    {
        return m_isOpen;
    }

  private:
    bool m_isOpen;
};

class Menu final : NonCopyable
{
  public:
    explicit Menu(const char *label) : m_isOpen(ImGui::BeginMenu(label))
    {
    }
    ~Menu()
    {
        if (m_isOpen)
        {
            ImGui::EndMenu();
        }
    }
    explicit operator bool() const
    {
        return m_isOpen;
    }

  private:
    bool m_isOpen;
};

class Disabled final : NonCopyable
{
  public:
    explicit Disabled(bool isDisabled = true)
    {
        ImGui::BeginDisabled(isDisabled);
    }
    ~Disabled()
    {
        ImGui::EndDisabled();
    }
};

class StyleColor final : NonCopyable
{
  public:
    StyleColor(ImGuiCol index, ImU32 color)
    {
        ImGui::PushStyleColor(index, color);
    }
    ~StyleColor()
    {
        ImGui::PopStyleColor();
    }
};

class ClipRect final : NonCopyable
{
  public:
    ClipRect(ImVec2 min, ImVec2 max, bool intersectWithCurrent)
    {
        ImGui::PushClipRect(min, max, intersectWithCurrent);
    }
    ~ClipRect()
    {
        ImGui::PopClipRect();
    }
};

} // namespace mms::gui::scoped
