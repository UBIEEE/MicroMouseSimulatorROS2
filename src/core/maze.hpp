#pragma once

#include <cstdint>
#include <expected>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

namespace mms
{

enum class Direction : uint8_t
{
    North,
    East,
    South,
    West,
};

constexpr Direction OppositeOf(Direction direction)
{
    return static_cast<Direction>((static_cast<uint8_t>(direction) + 2) % 4);
}

struct Cell
{
    int X = 0, Y = 0;

    constexpr bool operator==(const Cell &) const = default;
};

/**
 * A MicroMouse maze of square cells. (0, 0) is the bottom left (south-west) cell, +X is east and +Y is north.
 *
 * Mazes are stored as text files in the format used by https://github.com/micromouseonline/mazefiles:
 *
 *   o---o---o---o
 *   | G         |
 *   o   o---o   o
 *   | S |       |
 *   o---o---o---o
 *
 * The outer walls are always present.
 */
class Maze final
{
  public:
    static constexpr int kMaxSize = 64;

    // A classic 16x16 maze with no inner walls except around the start cell, and the middle 2x2 cells as the goal.
    Maze();

    /**
     * Create a maze with no inner walls except around the start cell, which is walled on all sides but north.
     *
     * @param goalMin, goalMax Opposite corners of the rectangle of goal cells.
     */
    static std::expected<Maze, std::string> Create(int width, int height, Cell start, Cell goalMin, Cell goalMax);

    // Error messages don't include the file's path.
    static std::expected<Maze, std::string> Parse(std::string_view text);
    static std::expected<Maze, std::string> ParseFromFile(const std::filesystem::path &path);

    // Always ends with a newline.
    std::string ToString() const;
    std::expected<void, std::string> SaveToFile(const std::filesystem::path &path) const;

    bool operator==(const Maze &) const = default;

    int GetWidth() const
    {
        return m_width;
    }

    int GetHeight() const
    {
        return m_height;
    }

    bool Contains(Cell cell) const
    {
        return cell.X >= 0 && cell.X < m_width && cell.Y >= 0 && cell.Y < m_height;
    }

    bool IsWall(Cell cell, Direction direction) const;
    // Also updates the neighboring cell. Outer walls can't be removed, so this ignores them.
    void SetWall(Cell cell, Direction direction, bool isPresent);
    bool IsOuterWall(Cell cell, Direction direction) const;

    Cell GetStart() const
    {
        return m_start;
    }
    void SetStart(Cell cell);

    // The direction the robot faces when it starts: the start cell's only opening, or north if it has more than one.
    Direction GetStartHeading() const;

    bool IsGoal(Cell cell) const;
    void SetGoal(Cell cell, bool isGoal);

  private:
    Maze(int width, int height);

    // Index of the wall on the south side of cell (x, y), y may be m_height for the north side of the top row.
    size_t HorizontalWallIndex(int x, int y) const
    {
        return static_cast<size_t>(y) * m_width + x;
    }

    // Index of the wall on the west side of cell (x, y), x may be m_width for the east side of the last column.
    size_t VerticalWallIndex(int x, int y) const
    {
        return static_cast<size_t>(y) * (m_width + 1) + x;
    }

    void AddOuterWalls();

  private:
    int m_width = 0, m_height = 0;
    std::vector<bool> m_horizontalWalls; // m_width * (m_height + 1)
    std::vector<bool> m_verticalWalls;   // (m_width + 1) * m_height
    std::vector<bool> m_goal;            // m_width * m_height
    Cell m_start;
};

} // namespace mms
