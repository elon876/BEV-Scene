#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <pcl/io/pcd_io.h>

#include "bev_scene/map_tools.h"

using bev_scene::SE3;
namespace fs = std::filesystem;
using bev_scene::loop::VoxelHashFilter;
using bev_scene::loop::transformCloud;

namespace {

void usage()
{
  std::fprintf(stderr,
               "usage: export_map --loop-dir DIR [--out map.pcd] [--cloud rgb|geo] [--poses corrected|odom]\n"
               "                  [--resolution 0.05] [--ascii]\n");
}

struct KeyframeRow {
  int id;
  double t;
  SE3 odom, corrected;
};

SE3 readPose(std::istream& is)
{
  double tx, ty, tz, qx, qy, qz, qw;
  if (!(is >> tx >> ty >> tz >> qx >> qy >> qz >> qw) ||
      !Eigen::Vector3d(tx, ty, tz).allFinite() ||
      !(Eigen::Quaterniond(qw, qx, qy, qz).norm() > 1e-9))
    throw std::runtime_error("Invalid keyframe pose");
  return SE3(Eigen::Quaterniond(qw, qx, qy, qz).normalized(), Eigen::Vector3d(tx, ty, tz));
}

template <typename PointT>
int exportMap(const std::vector<KeyframeRow>& rows, const fs::path& dir, const std::string& suffix, bool odom,
              double resolution, const std::string& out, bool ascii)
{
  VoxelHashFilter<PointT> filter(resolution > 0 ? resolution : 1e-6);
  typename pcl::PointCloud<PointT>::Ptr raw(new pcl::PointCloud<PointT>());
  size_t n_in = 0, n_kf = 0;
  for (const auto& r : rows) {
    char name[32];
    std::snprintf(name, sizeof(name), "%06d", r.id);
    const fs::path file = dir / "keyframes" / (std::string(name) + suffix);
    if (!fs::exists(file)) {
      if (suffix == "_geo.pcd") throw std::runtime_error("Missing " + file.string());
      continue;
    }
    pcl::PointCloud<PointT> sub;
    if (pcl::io::loadPCDFile(file.string(), sub) != 0) {
      std::fprintf(stderr, "[export_map] cannot read %s\n", file.string().c_str());
      return 1;
    }
    const auto placed = transformCloud(sub, odom ? r.odom : r.corrected);
    n_in += placed->size();
    ++n_kf;
    if (resolution > 0) filter.add(*placed);
    else *raw += *placed;
  }
  if (n_kf == 0) {
    std::fprintf(stderr, "[export_map] no submaps *%s in %s/keyframes\n", suffix.c_str(), dir.string().c_str());
    return 1;
  }
  if (n_kf < rows.size())
    std::fprintf(stderr, "Skipped %zu keyframes without RGB data\n", rows.size() - n_kf);
  const auto map = resolution > 0 ? filter.result() : raw;
  const int rc = ascii ? pcl::io::savePCDFileASCII(out, *map) : pcl::io::savePCDFileBinary(out, *map);
  if (rc != 0) {
    std::fprintf(stderr, "[export_map] cannot write %s\n", out.c_str());
    return 1;
  }
  std::fprintf(stderr, "[export_map] %zu submaps, %zu points -> %zu points (%s poses, voxel %.3f m) -> %s\n", n_kf,
               n_in, map->size(), odom ? "odometry" : "corrected", resolution, out.c_str());
  return 0;
}

}  // namespace

int main(int argc, char** argv) try
{
  std::string loop_dir, out = "map.pcd", cloud = "rgb", poses = "corrected";
  double resolution = 0.05;
  bool ascii = false;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) { usage(); std::exit(2); }
      return argv[++i];
    };
    if (a == "--loop-dir") loop_dir = next();
    else if (a == "--out") out = next();
    else if (a == "--cloud") cloud = next();
    else if (a == "--poses") poses = next();
    else if (a == "--resolution") {
      auto value = next();
      size_t end;
      resolution = std::stod(value, &end);
      if (end != value.size()) throw std::runtime_error("Invalid resolution");
    }
    else if (a == "--ascii") ascii = true;
    else { usage(); return 2; }
  }
  if (loop_dir.empty() || (cloud != "rgb" && cloud != "geo") || (poses != "corrected" && poses != "odom")) {
    usage();
    return 2;
  }

  if (!std::isfinite(resolution) || resolution < 0) throw std::runtime_error("Invalid resolution");
  if (fs::exists(out) || fs::is_symlink(out)) throw std::runtime_error("Output already exists: " + out);
  std::ifstream index(fs::path(loop_dir) / "keyframes.csv");
  if (!index) {
    std::fprintf(stderr, "[export_map] cannot read %s/keyframes.csv\n", loop_dir.c_str());
    return 1;
  }
  std::vector<KeyframeRow> rows;
  std::string line;
  while (std::getline(index, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream is(line);
    KeyframeRow r;
    is >> r.id >> r.t;
    r.odom = readPose(is);
    r.corrected = readPose(is);
    if (r.id < 0 || (!rows.empty() && r.id <= rows.back().id))
      throw std::runtime_error("Expected increasing keyframe IDs");
    rows.push_back(r);
  }
  if (!fs::path(out).parent_path().empty()) fs::create_directories(fs::path(out).parent_path());
  const bool odom = poses == "odom";
  return cloud == "rgb" ? exportMap<pcl::PointXYZRGB>(rows, loop_dir, "_rgb.pcd", odom, resolution, out, ascii)
                        : exportMap<pcl::PointXYZINormal>(rows, loop_dir, "_geo.pcd", odom, resolution, out, ascii);
}
catch (const std::exception& e) {
  std::fprintf(stderr, "export_map: %s\n", e.what());
  return 1;
}
