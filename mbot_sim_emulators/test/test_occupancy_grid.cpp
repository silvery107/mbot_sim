#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "mbot_sim_emulators/geometry.hpp"
#include "mbot_sim_emulators/occupancy_grid.hpp"
#include "mbot_sim_emulators/raycast.hpp"

using namespace mbot_sim_emulators;

namespace
{

// 2 m x 2 m square centred on the world origin, 1 cm cells, with a one-cell
// wall around the border. The free interior is [-0.99, 0.99]^2.
OccupancyGrid makeRoom(const Pose2D & origin = {-1.0, -1.0, 0.0})
{
  OccupancyGrid grid;
  grid.width = 200;
  grid.height = 200;
  grid.resolution = 0.01;
  grid.origin = origin;
  grid.cells.assign(200 * 200, 0);
  for (int i = 0; i < 200; ++i) {
    grid.cells[i] = 1;                // bottom row
    grid.cells[199 * 200 + i] = 1;    // top row
    grid.cells[i * 200] = 1;          // left column
    grid.cells[i * 200 + 199] = 1;    // right column
  }
  return grid;
}

void setCell(OccupancyGrid & grid, int ix, int iy)
{
  grid.cells[static_cast<std::size_t>(iy) * grid.width + ix] = 1;
}

// Distance from (x, y) inside the room to its inner wall face along `angle`.
double roomDistance(double x, double y, double angle)
{
  const double dx = std::cos(angle);
  const double dy = std::sin(angle);
  double t = std::numeric_limits<double>::infinity();
  if (dx > 0) {t = std::min(t, (0.99 - x) / dx);}
  if (dx < 0) {t = std::min(t, (-0.99 - x) / dx);}
  if (dy > 0) {t = std::min(t, (0.99 - y) / dy);}
  if (dy < 0) {t = std::min(t, (-0.99 - y) / dy);}
  return t;
}

class TempDir
{
public:
  TempDir()
  : path_(std::filesystem::temp_directory_path() /
      (std::string("mbot_sim_emulators_") +
      ::testing::UnitTest::GetInstance()->current_test_info()->name()))
  {
    std::filesystem::create_directories(path_);
  }
  ~TempDir() {std::filesystem::remove_all(path_);}
  std::filesystem::path operator/(const std::string & name) const {return path_ / name;}

private:
  std::filesystem::path path_;
};

void writeFile(const std::filesystem::path & path, const std::string & content)
{
  std::ofstream out(path, std::ios::binary);
  out << content;
}

}  // namespace

TEST(Raycast, AxisAlignedWalls)
{
  const OccupancyGrid room = makeRoom();
  for (const double angle : {0.0, kPi / 2, kPi, -kPi / 2}) {
    const auto hit = castRay(room, 0.0, 0.0, angle, 12.0);
    ASSERT_TRUE(hit.has_value()) << angle;
    EXPECT_NEAR(hit->distance, 0.99, 1e-9) << angle;
    EXPECT_NEAR(hit->cos_incidence, 1.0, 1e-9) << angle;
  }
}

TEST(Raycast, DiagonalIntoCorner)
{
  const OccupancyGrid room = makeRoom();
  for (const double angle : {kPi / 4, 3 * kPi / 4, -3 * kPi / 4, -kPi / 4}) {
    const auto hit = castRay(room, 0.0, 0.0, angle, 12.0);
    ASSERT_TRUE(hit.has_value()) << angle;
    EXPECT_NEAR(hit->distance, 0.99 * std::sqrt(2.0), 1e-9) << angle;
  }
}

TEST(Raycast, ObliqueAnglesMatchAnalyticDistance)
{
  const OccupancyGrid room = makeRoom();
  const auto hit30 = castRay(room, 0.0, 0.0, kPi / 6, 12.0);
  ASSERT_TRUE(hit30.has_value());
  EXPECT_NEAR(hit30->distance, 0.99 / std::cos(kPi / 6), 1e-9);
  EXPECT_NEAR(hit30->cos_incidence, std::cos(kPi / 6), 1e-9);

  for (const auto & origin : {Pose2D{0.123, -0.456, 0.0}, Pose2D{-0.9871, 0.5555, 0.0},
      Pose2D{0.005, 0.005, 0.0}})
  {
    for (int k = 0; k < 720; ++k) {
      const double angle = -kPi + k * kTwoPi / 720 + 1e-3;
      const auto hit = castRay(room, origin.x, origin.y, angle, 12.0);
      ASSERT_TRUE(hit.has_value());
      EXPECT_NEAR(hit->distance, roomDistance(origin.x, origin.y, angle), 1e-9)
        << "origin " << origin.x << ", " << origin.y << " angle " << angle;
    }
  }
}

TEST(Raycast, InteriorObstacleAndLimits)
{
  OccupancyGrid room = makeRoom();
  setCell(room, 150, 100);  // x in [0.50, 0.51), y in [0.00, 0.01)
  const auto hit = castRay(room, 0.0, 0.005, 0.0, 12.0);
  ASSERT_TRUE(hit.has_value());
  EXPECT_NEAR(hit->distance, 0.5, 1e-9);

  EXPECT_FALSE(castRay(room, 0.0, 0.005, 0.0, 0.4).has_value());
  EXPECT_TRUE(castRay(room, 0.0, 0.005, 0.0, 0.5).has_value());

  // A ray that starts inside a wall cell hits immediately.
  const auto inside = castRay(room, 0.995, 0.3, kPi, 12.0);
  ASSERT_TRUE(inside.has_value());
  EXPECT_DOUBLE_EQ(inside->distance, 0.0);
}

TEST(Raycast, OpenGridAndOutsideOrigin)
{
  OccupancyGrid open = makeRoom();
  std::fill(open.cells.begin(), open.cells.end(), 0);
  EXPECT_FALSE(castRay(open, 0.0, 0.0, 0.3, 12.0).has_value());

  const OccupancyGrid room = makeRoom();
  // From outside the grid the ray enters through the wall at x = -1.
  const auto entering = castRay(room, -2.0, 0.005, 0.0, 12.0);
  ASSERT_TRUE(entering.has_value());
  EXPECT_NEAR(entering->distance, 1.0, 1e-9);
  EXPECT_FALSE(castRay(room, -2.0, 0.005, kPi, 12.0).has_value());
  EXPECT_FALSE(castRay(room, -2.0, 0.005, 0.0, 0.9).has_value());
}

TEST(Raycast, GrazingIncidence)
{
  const OccupancyGrid room = makeRoom();
  const double angle = 0.5 * kPi - 0.05;  // nearly parallel to the right wall
  const auto hit = castRay(room, 0.9, -0.9, angle, 12.0);
  ASSERT_TRUE(hit.has_value());
  EXPECT_NEAR(hit->distance, roomDistance(0.9, -0.9, angle), 1e-9);
  EXPECT_NEAR(hit->cos_incidence, std::cos(angle), 1e-9);
}

TEST(Raycast, RotatedGridOrigin)
{
  const double yaw = 0.3;
  const Pose2D corner{
    -std::cos(yaw) + std::sin(yaw), -std::sin(yaw) - std::cos(yaw), yaw};
  const OccupancyGrid room = makeRoom(corner);
  for (const double angle : {0.0, kPi / 2, kPi / 4}) {
    const auto hit = castRay(room, 0.0, 0.0, yaw + angle, 12.0);
    ASSERT_TRUE(hit.has_value());
    EXPECT_NEAR(hit->distance, roomDistance(0.0, 0.0, angle), 1e-9);
  }
}

TEST(MapLoader, ReadsPgmWithCommentsAndFlipsRows)
{
  TempDir dir;
  // 3 x 2 image. Top row: occupied, free, unknown. Bottom row: free, occupied, free.
  const std::string pixels = {'\x00', '\xfe', '\xcd', '\xfe', '\x00', '\xfe'};
  writeFile(dir / "room.pgm", "P5\n# CREATOR: test\n3 2\n255\n" + pixels);
  writeFile(
    dir / "room.yaml",
    "image: room.pgm\nresolution: 0.05\norigin: [-1.0, 2.0, 0.0]\n"
    "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n");

  const OccupancyGrid grid = loadMap((dir / "room.yaml").string());
  EXPECT_EQ(grid.width, 3);
  EXPECT_EQ(grid.height, 2);
  EXPECT_DOUBLE_EQ(grid.resolution, 0.05);
  EXPECT_DOUBLE_EQ(grid.origin.x, -1.0);
  EXPECT_DOUBLE_EQ(grid.origin.y, 2.0);
  // Image row 0 is the top of the map, grid row 0 is the bottom.
  EXPECT_TRUE(grid.occupied(0, 1));
  EXPECT_FALSE(grid.occupied(1, 1));
  EXPECT_FALSE(grid.occupied(2, 1));
  EXPECT_FALSE(grid.occupied(0, 0));
  EXPECT_TRUE(grid.occupied(1, 0));
  EXPECT_FALSE(grid.occupied(2, 0));
}

TEST(MapLoader, NegateAndSixteenBit)
{
  TempDir dir;
  const std::string pixels = {'\xff', '\xff', '\x00', '\x00'};  // 65535, 0
  writeFile(dir / "wide.pgm", "P5 2 1 65535\n" + pixels);
  writeFile(
    dir / "wide.yaml",
    "image: wide.pgm\nresolution: 0.1\norigin: [0, 0, 0]\nnegate: 1\n");
  const OccupancyGrid grid = loadMap((dir / "wide.yaml").string());
  EXPECT_TRUE(grid.occupied(0, 0));
  EXPECT_FALSE(grid.occupied(1, 0));
}

TEST(MapLoader, ReportsErrors)
{
  TempDir dir;
  EXPECT_THROW(loadMap((dir / "missing.yaml").string()), std::runtime_error);

  writeFile(dir / "no_image.yaml", "resolution: 0.05\norigin: [0, 0, 0]\n");
  EXPECT_THROW(loadMap((dir / "no_image.yaml").string()), std::runtime_error);

  writeFile(dir / "ascii.pgm", "P2\n1 1\n255\n0\n");
  writeFile(dir / "ascii.yaml", "image: ascii.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n");
  EXPECT_THROW(loadMap((dir / "ascii.yaml").string()), std::runtime_error);

  writeFile(dir / "short.pgm", "P5\n4 4\n255\n\x01\x02");
  EXPECT_THROW(readPgm((dir / "short.pgm").string()), std::runtime_error);
}
