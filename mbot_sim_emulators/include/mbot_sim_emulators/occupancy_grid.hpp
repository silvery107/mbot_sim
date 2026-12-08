// Occupancy grid and map_server (YAML + binary PGM) loader (ROS-free).
#ifndef MBOT_SIM_EMULATORS__OCCUPANCY_GRID_HPP_
#define MBOT_SIM_EMULATORS__OCCUPANCY_GRID_HPP_

#include <yaml-cpp/yaml.h>

#include <cctype>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "mbot_sim_emulators/geometry.hpp"

namespace mbot_sim_emulators
{

struct OccupancyGrid
{
  int width{0};
  int height{0};
  double resolution{0.0};  // [m/cell]
  Pose2D origin;           // world pose of the lower-left corner of cell (0, 0)
  // Row-major, row 0 is the bottom row (y = origin), 1 = occupied.
  std::vector<uint8_t> cells;

  bool occupied(int ix, int iy) const
  {
    return cells[static_cast<std::size_t>(iy) * static_cast<std::size_t>(width) +
             static_cast<std::size_t>(ix)] != 0;
  }
};

struct PgmImage
{
  int width{0};
  int height{0};
  int max_value{255};
  std::vector<uint16_t> pixels;  // row-major, row 0 is the top of the image
};

enum class MapMode { kTrinary, kScale, kRaw };

struct MapMetadata
{
  double resolution{0.05};
  Pose2D origin;
  bool negate{false};
  double occupied_thresh{0.65};
  MapMode mode{MapMode::kTrinary};
};

// Reads a binary (P5) PGM with 8 or 16 bit samples.
inline PgmImage readPgm(const std::string & path)
{
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    throw std::runtime_error("cannot open PGM file '" + path + "'");
  }
  const auto fail = [&path](const std::string & what) {
      return std::runtime_error("PGM file '" + path + "': " + what);
    };
  // Header tokens are separated by whitespace and may be interleaved with '#' comments.
  const auto next_token = [&in, &fail]() {
      std::string token;
      while (token.empty()) {
        const int c = in.get();
        if (c == std::char_traits<char>::eof()) {
          throw fail("truncated header");
        }
        if (c == '#') {
          in.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        } else if (!std::isspace(c)) {
          token.push_back(static_cast<char>(c));
          while (in.peek() != std::char_traits<char>::eof() && !std::isspace(in.peek()) &&
            in.peek() != '#')
          {
            token.push_back(static_cast<char>(in.get()));
          }
        }
      }
      return token;
    };
  const auto next_int = [&next_token, &fail]() {
      const std::string token = next_token();
      try {
        return std::stoi(token);
      } catch (const std::exception &) {
        throw fail("bad header value '" + token + "'");
      }
    };

  if (next_token() != "P5") {
    throw fail("only binary P5 PGM is supported");
  }
  PgmImage image;
  image.width = next_int();
  image.height = next_int();
  image.max_value = next_int();
  if (image.width <= 0 || image.height <= 0 || image.max_value <= 0 ||
    image.max_value > 65535)
  {
    throw fail("bad header");
  }
  in.get();  // the single whitespace character that ends the header

  const std::size_t count = static_cast<std::size_t>(image.width) *
    static_cast<std::size_t>(image.height);
  const std::size_t bytes_per_sample = image.max_value < 256 ? 1 : 2;
  std::vector<unsigned char> raw(count * bytes_per_sample);
  in.read(reinterpret_cast<char *>(raw.data()), static_cast<std::streamsize>(raw.size()));
  if (static_cast<std::size_t>(in.gcount()) != raw.size()) {
    throw fail("truncated pixel data");
  }
  image.pixels.resize(count);
  for (std::size_t i = 0; i < count; ++i) {
    image.pixels[i] = bytes_per_sample == 1 ?
      raw[i] : static_cast<uint16_t>((raw[2 * i] << 8) | raw[2 * i + 1]);
  }
  return image;
}

// Applies the map_server occupancy rule: a cell is occupied when its occupancy
// probability is strictly greater than occupied_thresh.
inline OccupancyGrid gridFromImage(const PgmImage & image, const MapMetadata & meta)
{
  OccupancyGrid grid;
  grid.width = image.width;
  grid.height = image.height;
  grid.resolution = meta.resolution;
  grid.origin = meta.origin;
  grid.cells.assign(image.pixels.size(), 0);
  for (int row = 0; row < image.height; ++row) {
    const int iy = image.height - 1 - row;
    for (int ix = 0; ix < image.width; ++ix) {
      const uint16_t value = image.pixels[static_cast<std::size_t>(row) * image.width + ix];
      bool occupied = false;
      if (meta.mode == MapMode::kRaw) {
        occupied = value <= 100 && value / 100.0 > meta.occupied_thresh;
      } else {
        const double shade = static_cast<double>(value) / image.max_value;
        occupied = (meta.negate ? shade : 1.0 - shade) > meta.occupied_thresh;
      }
      grid.cells[static_cast<std::size_t>(iy) * grid.width + ix] = occupied ? 1 : 0;
    }
  }
  return grid;
}

// Loads a map_server YAML file (image, resolution, origin, negate,
// occupied_thresh, mode). A relative image path is relative to the YAML file.
inline OccupancyGrid loadMap(const std::string & yaml_path)
{
  const auto fail = [&yaml_path](const std::string & what) {
      return std::runtime_error("map '" + yaml_path + "': " + what);
    };
  try {
    const YAML::Node doc = YAML::LoadFile(yaml_path);
    for (const char * key : {"image", "resolution", "origin"}) {
      if (!doc[key]) {
        throw fail(std::string("missing key '") + key + "'");
      }
    }
    MapMetadata meta;
    meta.resolution = doc["resolution"].as<double>();
    if (meta.resolution <= 0.0) {
      throw fail("resolution must be positive");
    }
    const YAML::Node origin = doc["origin"];
    if (!origin.IsSequence() || origin.size() < 2) {
      throw fail("origin must be [x, y, yaw]");
    }
    meta.origin = {
      origin[0].as<double>(), origin[1].as<double>(),
      origin.size() > 2 ? origin[2].as<double>() : 0.0};
    if (const YAML::Node negate = doc["negate"]) {
      // map_server files use 0/1, but accept true/false as well.
      const std::string text = negate.as<std::string>();
      meta.negate = text == "1" || text == "true" || text == "True";
    }
    if (const YAML::Node thresh = doc["occupied_thresh"]) {
      meta.occupied_thresh = thresh.as<double>();
    }
    if (const YAML::Node mode = doc["mode"]) {
      const std::string text = mode.as<std::string>();
      if (text == "trinary") {
        meta.mode = MapMode::kTrinary;
      } else if (text == "scale") {
        meta.mode = MapMode::kScale;
      } else if (text == "raw") {
        meta.mode = MapMode::kRaw;
      } else {
        throw fail("unknown mode '" + text + "'");
      }
    }
    std::filesystem::path image = doc["image"].as<std::string>();
    if (image.is_relative()) {
      image = std::filesystem::path(yaml_path).parent_path() / image;
    }
    return gridFromImage(readPgm(image.string()), meta);
  } catch (const YAML::Exception & e) {
    throw fail(e.what());
  }
}

}  // namespace mbot_sim_emulators

#endif  // MBOT_SIM_EMULATORS__OCCUPANCY_GRID_HPP_
