#include "bev_scene/loop_closure.h"
#include <pcl/io/pcd_io.h>
#include <pcl/common/io.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>

namespace fs = std::filesystem;
using namespace bev_scene;

template<class Point>
auto load(const fs::path& path, const char* attribute) {
  pcl::PCLPointCloud2 raw;
  if (pcl::io::loadPCDFile(path.string(), raw) < 0)
    throw std::runtime_error("Cannot read " + path.string());
  for (auto field : {"x", "y", "z", attribute}) {
    int i = pcl::getFieldIndex(raw, field);
    if (i < 0 || raw.fields[i].datatype != pcl::PCLPointField::FLOAT32)
      throw std::runtime_error(path.string() + " requires float32 field " + field);
  }
  auto cloud = pcl::make_shared<pcl::PointCloud<Point>>();
  pcl::fromPCLPointCloud2(raw, *cloud);
  if (cloud->empty()) throw std::runtime_error("Empty cloud " + path.string());
  for (const auto& p : *cloud)
    if (!p.getVector3fMap().allFinite()) throw std::runtime_error("Invalid XYZ in " + path.string());
  return cloud;
}

int main(int argc, char** argv) try {
  if (argc != 3 && argc != 4) {
    std::cerr << "Usage: bev_run frames.txt NEW_OUTPUT_DIR [--keyframes]\n";
    return 2;
  }
  const fs::path manifest(argv[1]);
  std::ifstream input(manifest);
  if (!input) throw std::runtime_error("Cannot open manifest");
  LoopClosureConfig config;
  if (argc == 4) {
    if (std::string(argv[3]) != "--keyframes") throw std::runtime_error("Unknown option");
    config.keyframe_interval = config.accumulate_frames = 1;
  }
  loop::LoopClosureModule engine(config, {}, argv[2]);
  std::string line;
  double last = -std::numeric_limits<double>::infinity();
  size_t count = 0;
  while (std::getline(input, line)) {
    std::istringstream row(line);
    row >> std::ws;
    if (row.eof() || row.peek() == '#') continue;
    FramePose pose;
    auto& p = pose.pos_end;
    Eigen::Quaterniond q;
    double t;
    std::string lidar, color, extra;
    if (!(row >> t >> p.x() >> p.y() >> p.z() >> q.x() >> q.y() >> q.z() >> q.w()
              >> lidar >> color) || (row >> extra) || !std::isfinite(t) || t <= last ||
        !p.allFinite() || !std::isfinite(q.norm()) || q.norm() < 1e-9)
      throw std::runtime_error("Invalid frame: " + line);
    last = t;
    pose.rot_end = q.normalized().toRotationMatrix();
    auto scan = load<pcl::PointXYZI>(manifest.parent_path()/lidar, "intensity");
    auto geo = pcl::make_shared<PointCloudXYZI>();
    pcl::copyPointCloud(*scan, *geo);
    PointCloudXYZRGB::Ptr rgb;
    if (color != "-") rgb = load<PointTypeRGB>(manifest.parent_path()/color, "rgb");
    engine.processColorFrame(pose, geo, rgb, t);
    ++count;
  }
  if (!count || input.bad()) throw std::runtime_error("Empty or unreadable manifest");
  engine.stop();
  std::cout << count << " frames, " << engine.keyframes().size() << " keyframes, "
            << engine.loops().size() << " loops\n";
  return 0;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
