#include "maze.hpp"

#include <algorithm>
#include <format>
#include <fstream>
#include <sstream>

namespace mms
{

static constexpr int kClassicSize = 16;

Maze::Maze() : Maze(*Create(kClassicSize, kClassicSize, {0, 0}, {7, 7}, {8, 8}))
{
}

Maze::Maze(int width, int height)
    : m_width(width), m_height(height), m_horizontalWalls(static_cast<size_t>(width) * (height + 1)),
      m_verticalWalls(static_cast<size_t>(width + 1) * height), m_goal(static_cast<size_t>(width) * height)
{
    AddOuterWalls();
}

std::expected<Maze, std::string> Maze::Create(int width, int height, Cell start, Cell goalMin, Cell goalMax)
{
    if (width < 1 || width > kMaxSize || height < 1 || height > kMaxSize)
    {
        return std::unexpected(std::format("The maze size must be from 1 to {} cells", kMaxSize));
    }

    Maze maze(width, height);
    if (!maze.Contains(start) || !maze.Contains(goalMin) || !maze.Contains(goalMax))
    {
        return std::unexpected("The start and goal cells must be inside of the maze");
    }

    maze.m_start = start;
    maze.SetWall(start, Direction::East, true);
    maze.SetWall(start, Direction::South, true);
    maze.SetWall(start, Direction::West, true);

    for (int y = std::min(goalMin.Y, goalMax.Y); y <= std::max(goalMin.Y, goalMax.Y); y++)
    {
        for (int x = std::min(goalMin.X, goalMax.X); x <= std::max(goalMin.X, goalMax.X); x++)
        {
            maze.SetGoal({x, y}, true);
        }
    }

    return maze;
}

void Maze::AddOuterWalls()
{
    for (int x = 0; x < m_width; x++)
    {
        m_horizontalWalls[HorizontalWallIndex(x, 0)] = true;
        m_horizontalWalls[HorizontalWallIndex(x, m_height)] = true;
    }
    for (int y = 0; y < m_height; y++)
    {
        m_verticalWalls[VerticalWallIndex(0, y)] = true;
        m_verticalWalls[VerticalWallIndex(m_width, y)] = true;
    }
}

bool Maze::IsWall(Cell cell, Direction direction) const
{
    if (!Contains(cell))
    {
        return false;
    }

    switch (direction)
    {
    case Direction::North:
        return m_horizontalWalls[HorizontalWallIndex(cell.X, cell.Y + 1)];
    case Direction::East:
        return m_verticalWalls[VerticalWallIndex(cell.X + 1, cell.Y)];
    case Direction::South:
        return m_horizontalWalls[HorizontalWallIndex(cell.X, cell.Y)];
    case Direction::West:
        return m_verticalWalls[VerticalWallIndex(cell.X, cell.Y)];
    }
    return false;
}

void Maze::SetWall(Cell cell, Direction direction, bool isPresent)
{
    if (!Contains(cell) || IsOuterWall(cell, direction))
    {
        return;
    }

    switch (direction)
    {
    case Direction::North:
        m_horizontalWalls[HorizontalWallIndex(cell.X, cell.Y + 1)] = isPresent;
        break;
    case Direction::East:
        m_verticalWalls[VerticalWallIndex(cell.X + 1, cell.Y)] = isPresent;
        break;
    case Direction::South:
        m_horizontalWalls[HorizontalWallIndex(cell.X, cell.Y)] = isPresent;
        break;
    case Direction::West:
        m_verticalWalls[VerticalWallIndex(cell.X, cell.Y)] = isPresent;
        break;
    }
}

bool Maze::IsOuterWall(Cell cell, Direction direction) const
{
    switch (direction)
    {
    case Direction::North:
        return cell.Y == m_height - 1;
    case Direction::East:
        return cell.X == m_width - 1;
    case Direction::South:
        return cell.Y == 0;
    case Direction::West:
        return cell.X == 0;
    }
    return false;
}

void Maze::SetStart(Cell cell)
{
    if (Contains(cell))
    {
        m_start = cell;
    }
}

Direction Maze::GetStartHeading() const
{
    int openings = 0;
    Direction opening = Direction::North;
    for (Direction direction : {Direction::North, Direction::East, Direction::South, Direction::West})
    {
        if (!IsWall(m_start, direction))
        {
            openings++;
            opening = direction;
        }
    }
    return openings == 1 ? opening : Direction::North;
}

bool Maze::IsGoal(Cell cell) const
{
    return Contains(cell) && m_goal[static_cast<size_t>(cell.Y) * m_width + cell.X];
}

void Maze::SetGoal(Cell cell, bool isGoal)
{
    if (Contains(cell))
    {
        m_goal[static_cast<size_t>(cell.Y) * m_width + cell.X] = isGoal;
    }
}

//
// Text format
//

std::string Maze::ToString() const
{
    std::string text;
    text.reserve(static_cast<size_t>(4 * m_width + 2) * (2 * m_height + 1));

    auto AppendHorizontalLine = [&](int y) {
        for (int x = 0; x < m_width; x++)
        {
            text += 'o';
            text += m_horizontalWalls[HorizontalWallIndex(x, y)] ? "---" : "   ";
        }
        text += "o\n";
    };

    for (int y = m_height - 1; y >= 0; y--)
    {
        AppendHorizontalLine(y + 1);

        for (int x = 0; x < m_width; x++)
        {
            text += m_verticalWalls[VerticalWallIndex(x, y)] ? '|' : ' ';
            text += ' ';
            text += m_start == Cell{x, y} ? 'S' : IsGoal({x, y}) ? 'G' : ' ';
            text += ' ';
        }
        text += m_verticalWalls[VerticalWallIndex(m_width, y)] ? '|' : ' ';
        text += '\n';
    }

    AppendHorizontalLine(0);
    return text;
}

std::expected<Maze, std::string> Maze::Parse(std::string_view text)
{
    std::vector<std::string> lines;
    {
        std::istringstream stream{std::string(text)};
        std::string line;
        while (std::getline(stream, line))
        {
            // Trailing whitespace (including '\r' from Windows line endings) never holds a wall.
            line.erase(line.find_last_not_of(" \t\r") + 1);
            lines.push_back(std::move(line));
        }
    }
    while (!lines.empty() && lines.back().empty())
    {
        lines.pop_back();
    }

    if (lines.size() < 3 || lines.size() % 2 == 0)
    {
        return std::unexpected(std::format("Expected an odd number of lines (at least 3), found {}", lines.size()));
    }
    if (lines[0].empty() || (lines[0].size() - 1) % 4 != 0)
    {
        return std::unexpected("Line 1: expected a row of posts and walls like \"o---o---o\"");
    }

    const int width = static_cast<int>((lines[0].size() - 1) / 4);
    const int height = static_cast<int>((lines.size() - 1) / 2);
    if (width > kMaxSize || height > kMaxSize)
    {
        return std::unexpected(std::format("The maze is {}x{} cells, the maximum is {}x{}", width, height, kMaxSize,
                                           kMaxSize));
    }

    const size_t lineLength = lines[0].size();
    Maze maze(width, height);
    bool hasStart = false;

    for (size_t i = 0; i < lines.size(); i++)
    {
        std::string &line = lines[i];
        if (line.size() > lineLength)
        {
            return std::unexpected(
                std::format("Line {}: expected at most {} characters, found {}", i + 1, lineLength, line.size()));
        }
        line.resize(lineLength, ' ');

        // Lines go from north to south.
        const int y = height - 1 - static_cast<int>(i / 2);

        if (i % 2 == 0) // o---o   o
        {
            for (int x = 0; x <= width; x++)
            {
                if (line[4 * x] == ' ')
                {
                    return std::unexpected(std::format("Line {}: missing post at column {}", i + 1, 4 * x + 1));
                }
            }
            for (int x = 0; x < width; x++)
            {
                const char wall = line[4 * x + 2];
                if (wall != '-' && wall != ' ')
                {
                    return std::unexpected(
                        std::format("Line {}: unexpected '{}' at column {}", i + 1, wall, 4 * x + 3));
                }
                maze.m_horizontalWalls[maze.HorizontalWallIndex(x, y + 1)] = (wall == '-');
            }
        }
        else // |   | S |
        {
            for (int x = 0; x <= width; x++)
            {
                const char wall = line[4 * x];
                if (wall != '|' && wall != ' ')
                {
                    return std::unexpected(std::format("Line {}: unexpected '{}' at column {}", i + 1, wall, 4 * x + 1));
                }
                maze.m_verticalWalls[maze.VerticalWallIndex(x, y)] = (wall == '|');
            }
            for (int x = 0; x < width; x++)
            {
                const char mark = line[4 * x + 2];
                if (mark == 'S')
                {
                    if (hasStart)
                    {
                        return std::unexpected(std::format("Line {}: the maze has more than one start cell", i + 1));
                    }
                    hasStart = true;
                    maze.m_start = {x, y};
                }
                else if (mark == 'G')
                {
                    maze.SetGoal({x, y}, true);
                }
            }
        }
    }

    maze.AddOuterWalls();
    return maze;
}

std::expected<Maze, std::string> Maze::ParseFromFile(const std::filesystem::path &path)
{
    std::ifstream file(path);
    if (!file)
    {
        return std::unexpected("Can't open the file");
    }

    std::ostringstream text;
    text << file.rdbuf();
    return Parse(text.str());
}

std::expected<void, std::string> Maze::SaveToFile(const std::filesystem::path &path) const
{
    std::ofstream file(path);
    if (!file)
    {
        return std::unexpected("Can't open the file for writing");
    }

    file << ToString();
    if (!file)
    {
        return std::unexpected("Can't write to the file");
    }
    return {};
}

} // namespace mms
