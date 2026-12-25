// Copyright 2026 PFA Navigation
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <sstream>
#include <string>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"

namespace tunnel_align
{

namespace
{

std::string trim(const std::string & s)
{
  const auto b = s.find_first_not_of(" \t\r\n");
  if (b == std::string::npos) {
    return "";
  }
  const auto e = s.find_last_not_of(" \t\r\n");
  return s.substr(b, e - b + 1);
}

std::string stripQuotes(const std::string & s)
{
  const std::string t = trim(s);
  if (t.size() >= 2 && ((t.front() == '"' && t.back() == '"') ||
                        (t.front() == '\'' && t.back() == '\'')))
  {
    return t.substr(1, t.size() - 2);
  }
  return t;
}

struct MaskYamlMeta
{
  std::string image_path;
  double resolution = 0.05;
  double origin_x = 0.0;
  double origin_y = 0.0;
  double origin_yaw = 0.0;
  int negate = 0;
  double occupied_thresh = 0.65;
};

bool parseMaskYaml(const std::filesystem::path & yaml_path, MaskYamlMeta & meta, std::string & err)
{
  std::ifstream ifs(yaml_path);
  if (!ifs.is_open()) {
    err = "Cannot open YAML file: " + yaml_path.string();
    return false;
  }
  std::string line;
  bool reading_origin_list = false;
  std::vector<double> origin_vals;
  try {
    while (std::getline(ifs, line)) {
      const auto hash = line.find('#');
      if (hash != std::string::npos) {
        line = line.substr(0, hash);
      }
      const std::string tline = trim(line);
      if (tline.empty()) {
        continue;
      }
      if (reading_origin_list) {
        if (tline.front() == '-') {
          const std::string item = trim(tline.substr(1));
          if (!item.empty()) {
            origin_vals.push_back(std::stod(item));
          }
          if (origin_vals.size() >= 3) {
            meta.origin_x = origin_vals[0];
            meta.origin_y = origin_vals[1];
            meta.origin_yaw = origin_vals[2];
            reading_origin_list = false;
          }
          continue;
        } else {
          if (origin_vals.size() >= 2) {
            meta.origin_x = origin_vals[0];
            meta.origin_y = origin_vals[1];
            meta.origin_yaw = (origin_vals.size() >= 3) ? origin_vals[2] : 0.0;
          }
          reading_origin_list = false;
        }
      }
      const auto colon = line.find(':');
      if (colon == std::string::npos) {
        continue;
      }
      const std::string key = trim(line.substr(0, colon));
      const std::string val = trim(line.substr(colon + 1));
      if (key == "image") {
        std::filesystem::path p(stripQuotes(val));
        if (p.is_relative()) {
          p = yaml_path.parent_path() / p;
        }
        meta.image_path = p.lexically_normal().string();
      } else if (key == "resolution") {
        meta.resolution = std::stod(val);
      } else if (key == "negate") {
        meta.negate = std::stoi(val);
      } else if (key == "occupied_thresh") {
        meta.occupied_thresh = std::stod(val);
      } else if (key == "origin") {
        if (val.empty()) {
          reading_origin_list = true;
          origin_vals.clear();
        } else {
          std::string cleaned = val;
          for (char & c : cleaned) {
            if (c == '[' || c == ']' || c == ',') {
              c = ' ';
            }
          }
          std::istringstream iss(cleaned);
          iss >> meta.origin_x >> meta.origin_y >> meta.origin_yaw;
        }
      }
    }
  } catch (const std::exception & ex) {
    err = "Malformed numeric field in YAML '" + yaml_path.string() + "': " + ex.what();
    return false;
  }
  if (reading_origin_list && origin_vals.size() >= 2) {
    meta.origin_x = origin_vals[0];
    meta.origin_y = origin_vals[1];
    meta.origin_yaw = (origin_vals.size() >= 3) ? origin_vals[2] : 0.0;
  }
  if (meta.image_path.empty() || meta.resolution <= 0.0) {
    err = "Invalid tunnel mask YAML (missing image or resolution): " + yaml_path.string();
    return false;
  }
  return true;
}

bool readPgmToken(std::istream & is, std::string & tok)
{
  tok.clear();
  char c = 0;
  while (is.get(c)) {
    if (c == '#') {
      std::string dummy;
      std::getline(is, dummy);
      continue;
    }
    if (std::isspace(static_cast<unsigned char>(c))) {
      continue;
    }
    tok.push_back(c);
    while (is.get(c)) {
      if (std::isspace(static_cast<unsigned char>(c))) {
        break;
      }
      if (c == '#') {
        std::string dummy;
        std::getline(is, dummy);
        break;
      }
      tok.push_back(c);
    }
    return true;
  }
  return false;
}

bool loadPgmToOccupancyGrid(
  const MaskYamlMeta & meta, const std::string & frame_id,
  nav_msgs::msg::OccupancyGrid & out, int & painted_cells, std::string & err)
{
  std::ifstream ifs(meta.image_path, std::ios::binary);
  if (!ifs.is_open()) {
    err = "Cannot open PGM file: " + meta.image_path;
    return false;
  }
  std::string magic, w_tok, h_tok, max_tok;
  if (!readPgmToken(ifs, magic) || !readPgmToken(ifs, w_tok) ||
      !readPgmToken(ifs, h_tok) || !readPgmToken(ifs, max_tok))
  {
    err = "Malformed PGM header: " + meta.image_path;
    return false;
  }
  if (magic != "P5" && magic != "P2") {
    err = "Unsupported PGM format (expected P5 or P2): " + magic;
    return false;
  }
  int width = 0;
  int height = 0;
  int maxval = 0;
  try {
    width = std::stoi(w_tok);
    height = std::stoi(h_tok);
    maxval = std::stoi(max_tok);
  } catch (const std::exception & e) {
    err = std::string("Malformed PGM header numbers in ") + meta.image_path + ": " + e.what();
    return false;
  }
  constexpr int kMaxPgmDim = 16384;
  if (
    width <= 0 || height <= 0 || width > kMaxPgmDim || height > kMaxPgmDim ||
    maxval <= 0 || maxval > 65535)
  {
    err = "Invalid PGM dimensions/maxval in: " + meta.image_path;
    return false;
  }

  const size_t n_pixels = static_cast<size_t>(width) * static_cast<size_t>(height);
  std::vector<int> pixels(n_pixels, maxval);
  if (magic == "P5") {
    if (maxval < 256) {
      std::vector<uint8_t> buf(n_pixels);
      ifs.read(reinterpret_cast<char *>(buf.data()), static_cast<std::streamsize>(buf.size()));
      if (ifs.gcount() != static_cast<std::streamsize>(buf.size())) {
        err = "Truncated P5 PGM payload: " + meta.image_path;
        return false;
      }
      for (size_t i = 0; i < buf.size(); ++i) {
        pixels[i] = static_cast<int>(buf[i]);
      }
    } else {
      std::vector<uint8_t> buf(n_pixels * 2U);
      ifs.read(reinterpret_cast<char *>(buf.data()), static_cast<std::streamsize>(buf.size()));
      if (ifs.gcount() != static_cast<std::streamsize>(buf.size())) {
        err = "Truncated 16-bit P5 PGM payload: " + meta.image_path;
        return false;
      }
      for (size_t i = 0; i < pixels.size(); ++i) {
        pixels[i] = (static_cast<int>(buf[2 * i]) << 8) | static_cast<int>(buf[2 * i + 1]);
      }
    }
  } else {
    for (size_t i = 0; i < pixels.size(); ++i) {
      std::string vtok;
      if (!readPgmToken(ifs, vtok)) {
        err = "Truncated P2 PGM payload: " + meta.image_path;
        return false;
      }
      try {
        pixels[i] = std::stoi(vtok);
      } catch (const std::exception & e) {
        err = std::string("Malformed P2 pixel value in ") + meta.image_path + ": " + e.what();
        return false;
      }
    }
  }

  out.header.frame_id = frame_id;
  out.info.resolution = static_cast<float>(meta.resolution);
  out.info.width = static_cast<uint32_t>(width);
  out.info.height = static_cast<uint32_t>(height);
  out.info.origin.position.x = meta.origin_x;
  out.info.origin.position.y = meta.origin_y;
  out.info.origin.position.z = 0.0;
  out.info.origin.orientation.x = 0.0;
  out.info.origin.orientation.y = 0.0;
  out.info.origin.orientation.z = std::sin(0.5 * meta.origin_yaw);
  out.info.origin.orientation.w = std::cos(0.5 * meta.origin_yaw);
  out.data.assign(n_pixels, 0);

  painted_cells = 0;
  const double inv_max = 1.0 / static_cast<double>(maxval);
  for (int row = 0; row < height; ++row) {
    // ROS OccupancyGrid row 0 is the bottom of the PGM image
    const int gy = height - 1 - row;
    for (int gx = 0; gx < width; ++gx) {
      const int pval = pixels[static_cast<size_t>(row * width + gx)];
      const double occ = meta.negate ? (static_cast<double>(pval) * inv_max)
                                     : (static_cast<double>(maxval - pval) * inv_max);
      if (occ >= meta.occupied_thresh) {
        out.data[static_cast<size_t>(gy * width + gx)] = 100;
        ++painted_cells;
      }
    }
  }
  return true;
}

bool readImageDimensions(
  const std::string & image_path, uint32_t & width, uint32_t & height, std::string & err)
{
  std::ifstream ifs(image_path, std::ios::binary);
  if (!ifs.is_open()) {
    err = "Cannot open map image file: " + image_path;
    return false;
  }

  uint8_t header[24] = {};
  ifs.read(reinterpret_cast<char *>(header), sizeof(header));
  const auto bytes_read = ifs.gcount();
  static constexpr uint8_t kPngSig[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
  if (bytes_read == static_cast<std::streamsize>(sizeof(header)) &&
      std::equal(std::begin(kPngSig), std::end(kPngSig), header) &&
      header[12] == 'I' && header[13] == 'H' && header[14] == 'D' && header[15] == 'R')
  {
    const uint32_t w = (static_cast<uint32_t>(header[16]) << 24) |
                       (static_cast<uint32_t>(header[17]) << 16) |
                       (static_cast<uint32_t>(header[18]) << 8) |
                       static_cast<uint32_t>(header[19]);
    const uint32_t h = (static_cast<uint32_t>(header[20]) << 24) |
                       (static_cast<uint32_t>(header[21]) << 16) |
                       (static_cast<uint32_t>(header[22]) << 8) |
                       static_cast<uint32_t>(header[23]);
    if (w == 0 || h == 0) {
      err = "Invalid PNG dimensions in: " + image_path;
      return false;
    }
    width = w;
    height = h;
    return true;
  }

  // Fallback to Netpbm (PGM P5/P2 or PPM P6/P3) header inspection
  ifs.clear();
  ifs.seekg(0, std::ios::beg);
  std::string magic, w_tok, h_tok, max_tok;
  if (!readPgmToken(ifs, magic) || !readPgmToken(ifs, w_tok) ||
      !readPgmToken(ifs, h_tok) || !readPgmToken(ifs, max_tok))
  {
    err = "Malformed PGM/PNG header in: " + image_path;
    return false;
  }
  if (magic != "P5" && magic != "P2" && magic != "P6" && magic != "P3") {
    err = "Unsupported base map image format '" + magic + "' in: " + image_path;
    return false;
  }
  try {
    const int w = std::stoi(w_tok);
    const int h = std::stoi(h_tok);
    const int maxval = std::stoi(max_tok);
    if (w <= 0 || h <= 0 || maxval <= 0 || maxval > 65535) {
      err = "Invalid PGM dimensions/maxval in: " + image_path;
      return false;
    }
    width = static_cast<uint32_t>(w);
    height = static_cast<uint32_t>(h);
  } catch (const std::exception & ex) {
    err = "Failed to parse image dimensions in '" + image_path + "': " + ex.what();
    return false;
  }
  return true;
}

bool validateMaskAgainstBaseMap(
  const std::filesystem::path & base_map_yaml,
  const MaskYamlMeta & mask_meta,
  uint32_t mask_width,
  uint32_t mask_height,
  std::string & err)
{
  MaskYamlMeta base_meta;
  std::string sub_err;
  if (!parseMaskYaml(base_map_yaml, base_meta, sub_err)) {
    err = "Failed to parse base map YAML '" + base_map_yaml.string() + "': " + sub_err;
    return false;
  }
  uint32_t base_w = 0;
  uint32_t base_h = 0;
  if (!readImageDimensions(base_meta.image_path, base_w, base_h, sub_err)) {
    err = "Failed to read base map image '" + base_meta.image_path + "': " + sub_err;
    return false;
  }

  constexpr double kResTol = 1e-5;
  constexpr double kOriginTol = 1e-3;
  const bool dim_ok = (mask_width == base_w && mask_height == base_h);
  const bool res_ok = (std::fabs(mask_meta.resolution - base_meta.resolution) <= kResTol);
  const bool ox_ok = (std::fabs(mask_meta.origin_x - base_meta.origin_x) <= kOriginTol);
  const bool oy_ok = (std::fabs(mask_meta.origin_y - base_meta.origin_y) <= kOriginTol);
  const bool yaw_ok = (std::fabs(mask_meta.origin_yaw - base_meta.origin_yaw) <= kOriginTol);
  if (dim_ok && res_ok && ox_ok && oy_ok && yaw_ok) {
    return true;
  }

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(4)
      << "Tunnel mask does not match base map '" << base_map_yaml.string() << "' ("
      << "mask=" << mask_width << "x" << mask_height
      << " res=" << mask_meta.resolution
      << " origin=[" << mask_meta.origin_x << "," << mask_meta.origin_y << "," << mask_meta.origin_yaw << "]"
      << " vs base=" << base_w << "x" << base_h
      << " res=" << base_meta.resolution
      << " origin=[" << base_meta.origin_x << "," << base_meta.origin_y << "," << base_meta.origin_yaw << "])";
  err = oss.str();
  return false;
}

std::filesystem::path resolveMaskYamlPath(
  const std::string & explicit_mask_yaml, const std::string & map_yaml)
{
  if (!explicit_mask_yaml.empty()) {
    return std::filesystem::path(explicit_mask_yaml);
  }
  if (map_yaml.empty()) {
    return {};
  }
  const std::filesystem::path mp(map_yaml);
  return mp.parent_path() / (mp.stem().string() + "_tunnel_mask.yaml");
}

}  // namespace

class TunnelMaskPublisherNode : public rclcpp::Node
{
public:
  TunnelMaskPublisherNode()
  : Node("tunnel_mask_publisher")
  {
    const auto mask_yaml = declare_parameter<std::string>("mask_yaml", "");
    const auto map_yaml = declare_parameter<std::string>("map_yaml", "");
    const auto topic = declare_parameter<std::string>("topic", "tunnel_mask_map");
    const auto frame_id = declare_parameter<std::string>("frame_id", "map");

    const auto resolved = resolveMaskYamlPath(mask_yaml, map_yaml);
    if (resolved.empty() || !std::filesystem::exists(resolved)) {
      RCLCPP_INFO(
        get_logger(),
        "No static tunnel mask YAML found (looked at '%s'); prior-map navigation will use live voxel_clearance.",
        resolved.string().c_str());
      return;
    }

    MaskYamlMeta meta;
    std::string err;
    if (!parseMaskYaml(resolved, meta, err)) {
      RCLCPP_ERROR(get_logger(), "%s", err.c_str());
      return;
    }
    nav_msgs::msg::OccupancyGrid grid;
    int painted = 0;
    if (!loadPgmToOccupancyGrid(meta, frame_id, grid, painted, err)) {
      RCLCPP_ERROR(get_logger(), "%s", err.c_str());
      return;
    }
    if (!map_yaml.empty()) {
      const std::filesystem::path base_path(map_yaml);
      if (std::filesystem::exists(base_path)) {
        if (!validateMaskAgainstBaseMap(base_path, meta, grid.info.width, grid.info.height, err)) {
          RCLCPP_ERROR(
            get_logger(),
            "Refusing to publish mismatched static tunnel mask '%s': %s. "
            "Re-paint the mask on the current base map with tools/map/paint_tunnel_mask.py.",
            resolved.string().c_str(), err.c_str());
          return;
        }
      } else {
        RCLCPP_WARN(
          get_logger(),
          "Base map YAML '%s' does not exist; skipping mask/base-map consistency validation.",
          map_yaml.c_str());
      }
    }
    grid.header.stamp = now();
    pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      topic, rclcpp::QoS(1).transient_local().reliable());
    pub_->publish(grid);
    RCLCPP_INFO(
      get_logger(),
      "Published static tunnel mask '%s' on '%s' (%ux%u res=%.3fm origin=(%.2f,%.2f) painted_cells=%d)",
      resolved.string().c_str(), topic.c_str(),
      grid.info.width, grid.info.height, grid.info.resolution,
      grid.info.origin.position.x, grid.info.origin.position.y, painted);
  }

private:
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_;
};

}  // namespace tunnel_align

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<tunnel_align::TunnelMaskPublisherNode>());
  rclcpp::shutdown();
  return 0;
}
