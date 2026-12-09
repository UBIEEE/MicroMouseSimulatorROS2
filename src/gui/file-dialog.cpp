#include "file-dialog.hpp"

#include <nfd.hpp>

namespace mms::gui
{

static nfdu8filteritem_t GetFilter(FileType type)
{
    switch (type)
    {
    case FileType::Maze:
        return {"Maze files", "txt"};
    case FileType::Config:
        return {"Configuration files", "yaml,yml"};
    }
    return {"All files", "*"};
}

std::optional<std::filesystem::path> OpenFileDialog(FileType type)
{
    const nfdu8filteritem_t filter = GetFilter(type);

    NFD::UniquePathU8 path;
    if (NFD::OpenDialog(path, &filter, 1) != NFD_OKAY)
    {
        return std::nullopt;
    }
    return std::filesystem::path(path.get());
}

std::optional<std::filesystem::path> SaveFileDialog(FileType type)
{
    const nfdu8filteritem_t filter = GetFilter(type);

    NFD::UniquePathU8 path;
    if (NFD::SaveDialog(path, &filter, 1) != NFD_OKAY)
    {
        return std::nullopt;
    }
    return std::filesystem::path(path.get());
}

} // namespace mms::gui
