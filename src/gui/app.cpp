#include "app.hpp"

#include "simulator-gui.hpp"

#include <Roboto_Medium_ttf.h>

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <nfd.h>

#if defined(__APPLE__)
#define GL_SILENCE_DEPRECATION
#include <OpenGL/gl3.h>
#else
#include <GL/gl.h>
#endif

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <system_error>

namespace mms::gui
{

static constexpr const char *kWindowTitle = "MicroMouse Simulator";
static constexpr int kDefaultWidth = 1280, kDefaultHeight = 720;
static constexpr float kFontSize = 15.0f;

// Window layout is saved per user, rather than in whichever directory the simulator was started from.
static std::filesystem::path GetSettingsPath()
{
    std::filesystem::path directory;
    if (const char *xdgConfigHome = std::getenv("XDG_CONFIG_HOME"); xdgConfigHome && *xdgConfigHome)
    {
        directory = xdgConfigHome;
    }
    else if (const char *home = std::getenv("HOME"); home && *home)
    {
        directory = std::filesystem::path(home) / ".config";
    }
    else
    {
        return {};
    }

    directory /= "micromouse-simulator";
    std::error_code error;
    std::filesystem::create_directories(directory, error);
    return error ? std::filesystem::path() : directory / "imgui.ini";
}

static void ApplyStyle()
{
    ImGuiStyle &style = ImGui::GetStyle();
    ImGui::StyleColorsDark(&style);

    style.PopupRounding = 2.0f;
    style.WindowRounding = 2.0f;
    style.ChildRounding = 2.0f;
    style.FrameRounding = 2.0f;
    style.ScrollbarRounding = 12.0f;
    style.GrabRounding = 2.0f;
    style.TabRounding = 2.0f;
    style.WindowMenuButtonPosition = ImGuiDir_None;
    style.WindowTitleAlign.x = 0.5f;
    style.FrameBorderSize = 1.0f;
    style.SeparatorTextBorderSize = 8.0f;
    style.SeparatorTextPadding = ImVec2(25.0f, 6.0f);
    style.Colors[ImGuiCol_DockingEmptyBg] = ImVec4(1.0f, 1.0f, 1.0f, 0.0f);

    style.FontSizeBase = kFontSize;
}

static void LoadFonts()
{
    ImFontConfig config;
    config.FontDataOwnedByAtlas = false;
    ImGui::GetIO().Fonts->AddFontFromMemoryTTF(Roboto_Medium_ttf, Roboto_Medium_ttf_size, kFontSize, &config);
}

// A full-window host for the dockspace, behind the menu bar.
static void BeginHostWindow()
{
    const ImGuiViewport *viewport = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(viewport->WorkPos);
    ImGui::SetNextWindowSize(viewport->WorkSize);
    ImGui::SetNextWindowViewport(viewport->ID);

    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    ImGui::Begin("Application", nullptr,
                 ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoCollapse |
                     ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoBringToFrontOnFocus |
                     ImGuiWindowFlags_NoNavFocus | ImGuiWindowFlags_NoBackground);
    ImGui::PopStyleVar(3);
}

bool RunApp(Simulator &simulator, const std::function<bool()> &keepRunning)
{
    glfwSetErrorCallback(
        [](int error, const char *description) { std::fprintf(stderr, "GLFW error %d: %s\n", error, description); });

    if (!glfwInit())
    {
        return false;
    }

#if defined(__APPLE__)
    const char *glslVersion = "#version 150";
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 2);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
#else
    const char *glslVersion = "#version 130";
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
#endif

    GLFWwindow *window = glfwCreateWindow(kDefaultWidth, kDefaultHeight, kWindowTitle, nullptr, nullptr);
    if (!window)
    {
        glfwTerminate();
        return false;
    }

    glfwSetWindowSizeLimits(window, 700, 500, GLFW_DONT_CARE, GLFW_DONT_CARE);
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1); // Vsync

    NFD_Init();

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();

    ImGuiIO &io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard | ImGuiConfigFlags_DockingEnable |
                      ImGuiConfigFlags_ViewportsEnable;
    io.ConfigDpiScaleFonts = true;
    io.ConfigDpiScaleViewports = true;
    io.ConfigWindowsMoveFromTitleBarOnly = false;

    const std::string settingsPath = GetSettingsPath().string();
    io.IniFilename = settingsPath.empty() ? nullptr : settingsPath.c_str();

    ApplyStyle();
    LoadFonts();

    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init(glslVersion);

    {
        SimulatorGUI gui(simulator);
        std::string title;

        while (!glfwWindowShouldClose(window) && !gui.ShouldQuit() && keepRunning())
        {
            glfwPollEvents();

            const std::string newTitle = std::format("{} - {:.1f}s", kWindowTitle, simulator.GetState().Time);
            if (newTitle != title)
            {
                title = newTitle;
                glfwSetWindowTitle(window, title.c_str());
            }

            ImGui_ImplOpenGL3_NewFrame();
            ImGui_ImplGlfw_NewFrame();
            ImGui::NewFrame();

            BeginHostWindow();
            gui.Present();
            ImGui::End();

            ImGui::Render();

            int width = 0, height = 0;
            glfwGetFramebufferSize(window, &width, &height);
            const ImVec4 clearColor = ImGui::GetStyle().Colors[ImGuiCol_WindowBg];
            glViewport(0, 0, width, height);
            glClearColor(clearColor.x, clearColor.y, clearColor.z, 1.0f);
            glClear(GL_COLOR_BUFFER_BIT);
            ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

            if (io.ConfigFlags & ImGuiConfigFlags_ViewportsEnable)
            {
                GLFWwindow *currentContext = glfwGetCurrentContext();
                ImGui::UpdatePlatformWindows();
                ImGui::RenderPlatformWindowsDefault();
                glfwMakeContextCurrent(currentContext);
            }

            glfwSwapBuffers(window);
        }
    }

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();

    NFD_Quit();

    glfwDestroyWindow(window);
    glfwTerminate();
    return true;
}

} // namespace mms::gui
