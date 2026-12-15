#include "core/simulator.hpp"
#include "gui/app.hpp"
#include "ros/ros-bridge.hpp"

#include <OptionParser.hpp>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <format>
#include <optional>
#include <stop_token>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

namespace
{

// Not std::print, which older compilers (e.g. GCC 13 on Ubuntu 24.04) don't have.
template <typename... Args> void Print(std::FILE *file, std::format_string<Args...> format, Args &&...args)
{
    std::fputs(std::format(format, std::forward<Args>(args)...).c_str(), file);
}

enum OptionItD
{
    kHelp,
    kConfig,
    kMaze,
    kHeadless,
    kRealistic,
};

const CommandLine::Option kOptions[] = {
    {
        .ID = kConfig,
        .Names = {"config", "c"},
        .RequiresValue = true,
        .ValueName = "path",
        .Help = "Configuration file (YAML), see config/example.yaml",
    },
    {
        .ID = kMaze,
        .Names = {"maze", "m"},
        .RequiresValue = true,
        .ValueName = "path",
        .Help = "Maze file to load, instead of the configuration's maze_file",
    },
    {
        .ID = kHeadless,
        .Names = {"headless"},
        .Help = "Run without the GUI",
    },
    {
        .ID = kRealistic,
        .Names = {"realistic"},
        .Help = "Simulate sensor noise and bias, wheel slip and other hardware errors, as if the configuration's "
                "errors.enabled was on",
    },
    {
        .ID = kHelp,
        .Names = {"help", "h"},
        .Help = "Show this message and exit",
    },
};

constexpr std::string_view kDescription = "A MicroMouse simulator, controlled over ROS 2. ROS arguments go at the end, "
                                          "after --ros-args.";

// Steps the simulator in real time.
void RunSimulator(std::stop_token stopToken, mms::Simulator &simulator)
{
    using Clock = std::chrono::steady_clock;
    constexpr auto kStepPeriod = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(mms::Simulator::kStepPeriod));
    // If the simulator falls further behind than this (e.g. the computer was asleep), skip ahead instead of catching up.
    constexpr auto kMaxLag = std::chrono::milliseconds(100);

    Clock::time_point nextStep = Clock::now();
    while (!stopToken.stop_requested())
    {
        simulator.Step();

        nextStep += kStepPeriod;
        const Clock::time_point now = Clock::now();
        if (now - nextStep > kMaxLag)
        {
            nextStep = now;
        }
        std::this_thread::sleep_until(nextStep);
    }
}

} // namespace

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    // The parsed options point into these strings.
    const std::vector<std::string> nonROSArgs = rclcpp::remove_ros_arguments(argc, argv);
    const std::string_view programName =
        nonROSArgs.empty() ? std::string_view("micromouse_simulator") : std::string_view(nonROSArgs[0]);
    std::vector<std::string_view> args;
    for (size_t i = 1; i < nonROSArgs.size(); i++)
    {
        args.push_back(nonROSArgs[i]);
    }

    std::optional<CommandLine> commandLine = CommandLine::Parse(programName, args, kOptions); // Prints errors.
    if (commandLine && !commandLine->Arguments.empty())
    {
        Print(stderr, "{}: unexpected argument: '{}'\n", programName, commandLine->Arguments[0]);
        commandLine.reset();
    }

    if (!commandLine)
    {
        Print(stderr, "Run {} --help to see the options.\n", programName);
        rclcpp::shutdown();
        return 1;
    }

    if (commandLine->Options.contains(kHelp))
    {
        CommandLine::PrintUsage(programName, kDescription, kOptions);
        rclcpp::shutdown();
        return 0;
    }

    mms::Simulator simulator;

    if (auto option = commandLine->Options.find(kConfig); option != commandLine->Options.end())
    {
        if (auto result = simulator.LoadConfig(std::filesystem::path(option->second)); !result)
        {
            Print(stderr, "Failed to load the configuration: {}\n", result.error());
            rclcpp::shutdown();
            return 1;
        }
    }

    if (auto option = commandLine->Options.find(kMaze); option != commandLine->Options.end())
    {
        if (auto result = simulator.LoadMaze(std::filesystem::path(option->second)); !result)
        {
            Print(stderr, "Failed to load the maze: {}\n", result.error());
            rclcpp::shutdown();
            return 1;
        }
    }

    if (commandLine->Options.contains(kRealistic))
    {
        mms::ErrorConfig errors = simulator.GetErrors();
        errors.Enabled = true;
        simulator.SetErrors(errors);
    }

    const bool isHeadless = commandLine->Options.contains(kHeadless);

    mms::RosBridge bridge(simulator);

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(bridge.GetNode());

    std::jthread simulatorThread(RunSimulator, std::ref(simulator));

    int exitCode = 0;
    if (isHeadless)
    {
        executor.spin(); // Until Ctrl+C
    }
    else
    {
        std::jthread rosThread([&executor] { executor.spin(); });

        // The GUI has to run on the main thread (at least on macOS).
        if (!mms::gui::RunApp(simulator, [] { return rclcpp::ok(); }))
        {
            Print(stderr, "Failed to open a window, use --headless to run without one\n");
            exitCode = 1;
        }

        executor.cancel();
    }

    rclcpp::shutdown();
    return exitCode;
}
