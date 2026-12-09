#include "core/maze.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>

using namespace mms;

// 4 wide, 3 tall
static constexpr const char *kSmallMaze = "o---o---o---o---o\n"
                                          "| G     |       |\n"
                                          "o   o---o   o   o\n"
                                          "|   |           |\n"
                                          "o   o   o---o   o\n"
                                          "| S |           |\n"
                                          "o---o---o---o---o\n";

TEST(Maze, DefaultIsClassic)
{
    const Maze maze;

    EXPECT_EQ(maze.GetWidth(), 16);
    EXPECT_EQ(maze.GetHeight(), 16);
    EXPECT_EQ(maze.GetStart(), (Cell{0, 0}));
    EXPECT_EQ(maze.GetStartHeading(), Direction::North);

    for (Cell cell : {Cell{7, 7}, Cell{7, 8}, Cell{8, 7}, Cell{8, 8}})
    {
        EXPECT_TRUE(maze.IsGoal(cell));
    }
    EXPECT_FALSE(maze.IsGoal({6, 7}));
    EXPECT_FALSE(maze.IsGoal({9, 8}));

    EXPECT_TRUE(maze.IsWall({0, 0}, Direction::East));
    EXPECT_FALSE(maze.IsWall({0, 0}, Direction::North));
    EXPECT_FALSE(maze.IsWall({5, 5}, Direction::North));
}

TEST(Maze, Parse)
{
    const std::expected<Maze, std::string> maze = Maze::Parse(kSmallMaze);
    ASSERT_TRUE(maze) << maze.error();

    EXPECT_EQ(maze->GetWidth(), 4);
    EXPECT_EQ(maze->GetHeight(), 3);
    EXPECT_EQ(maze->GetStart(), (Cell{0, 0}));
    EXPECT_TRUE(maze->IsGoal({0, 2}));
    EXPECT_FALSE(maze->IsGoal({1, 2}));

    EXPECT_TRUE(maze->IsWall({0, 0}, Direction::East));
    EXPECT_TRUE(maze->IsWall({1, 0}, Direction::West));
    EXPECT_FALSE(maze->IsWall({0, 0}, Direction::North));
    EXPECT_TRUE(maze->IsWall({2, 0}, Direction::North));
    EXPECT_TRUE(maze->IsWall({2, 1}, Direction::South));
    EXPECT_TRUE(maze->IsWall({1, 2}, Direction::East));
    EXPECT_TRUE(maze->IsWall({1, 2}, Direction::South));
    EXPECT_FALSE(maze->IsWall({3, 1}, Direction::West));

    EXPECT_EQ(maze->ToString(), kSmallMaze);
}

TEST(Maze, ParseIsLenient)
{
    // Windows line endings, trailing spaces trimmed (where there's no wall), and trailing blank lines.
    const std::expected<Maze, std::string> maze = Maze::Parse("o---o---o\r\n"
                                                              "|       |\r\n"
                                                              "o---o   o\r\n"
                                                              "| S\r\n"
                                                              "o---o---o\r\n"
                                                              "\r\n");
    ASSERT_TRUE(maze) << maze.error();
    EXPECT_EQ(maze->GetWidth(), 2);
    EXPECT_EQ(maze->GetHeight(), 2);
    EXPECT_FALSE(maze->IsWall({0, 0}, Direction::East));
    EXPECT_TRUE(maze->IsWall({1, 0}, Direction::East)); // Outer walls are always there.
    EXPECT_EQ(maze->GetStartHeading(), Direction::East);
}

TEST(Maze, ParseErrors)
{
    EXPECT_FALSE(Maze::Parse(""));
    EXPECT_FALSE(Maze::Parse("o---o\n|   |\n"));                        // Even number of lines
    EXPECT_FALSE(Maze::Parse("o---o-\n|   |\no---o\n"));                // Bad width
    EXPECT_FALSE(Maze::Parse("o---o\n|   |\no---o---o\n"));             // Line too long
    EXPECT_FALSE(Maze::Parse("o---o\n| x |\no-x-o\n"));                 // Unexpected wall character
    EXPECT_FALSE(Maze::Parse("o---o   o\n| S   S |\no---o---o\n"));     // Two start cells
    EXPECT_FALSE(Maze::Parse("o---    o\n|       |\no---o---o\n"));     // Missing post
}

TEST(Maze, HalfSize)
{
    const std::expected<Maze, std::string> maze = Maze::Create(32, 32, {0, 0}, {15, 15}, {16, 16});
    ASSERT_TRUE(maze) << maze.error();

    const std::expected<Maze, std::string> parsed = Maze::Parse(maze->ToString());
    ASSERT_TRUE(parsed) << parsed.error();
    EXPECT_EQ(*parsed, *maze);
}

TEST(Maze, SetWall)
{
    Maze maze;

    maze.SetWall({3, 3}, Direction::North, true);
    EXPECT_TRUE(maze.IsWall({3, 3}, Direction::North));
    EXPECT_TRUE(maze.IsWall({3, 4}, Direction::South));

    maze.SetWall({3, 4}, Direction::South, false);
    EXPECT_FALSE(maze.IsWall({3, 3}, Direction::North));

    // Outer walls can't be removed.
    maze.SetWall({0, 5}, Direction::West, false);
    EXPECT_TRUE(maze.IsWall({0, 5}, Direction::West));
}

TEST(Maze, CreateValidates)
{
    EXPECT_FALSE(Maze::Create(0, 5, {0, 0}, {1, 1}, {1, 1}));
    EXPECT_FALSE(Maze::Create(Maze::kMaxSize + 1, 5, {0, 0}, {1, 1}, {1, 1}));
    EXPECT_FALSE(Maze::Create(5, 5, {5, 0}, {1, 1}, {1, 1}));
    EXPECT_FALSE(Maze::Create(5, 5, {0, 0}, {1, 1}, {1, 5}));
}

TEST(Maze, SaveAndLoad)
{
    const std::filesystem::path path = std::filesystem::path(testing::TempDir()) / "mms-test-maze.txt";

    Maze maze;
    maze.SetWall({4, 4}, Direction::East, true);
    maze.SetStart({15, 0});
    ASSERT_TRUE(maze.SaveToFile(path));

    const std::expected<Maze, std::string> loaded = Maze::ParseFromFile(path);
    ASSERT_TRUE(loaded) << loaded.error();
    EXPECT_EQ(*loaded, maze);

    std::filesystem::remove(path);

    EXPECT_FALSE(Maze::ParseFromFile(path));
}
