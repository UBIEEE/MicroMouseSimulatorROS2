#pragma once

#include <filesystem>
#include <optional>

namespace mms::gui
{

enum class FileType
{
    Maze,   // .txt
    Config, // .yaml
};

// Native file dialogs. Both return nullopt when canceled. Only call these from the GUI thread.
std::optional<std::filesystem::path> OpenFileDialog(FileType type);
std::optional<std::filesystem::path> SaveFileDialog(FileType type);

} // namespace mms::gui
