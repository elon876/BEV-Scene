// Both adapters use a single-threaded spinner. Match acquisition times, never arrival times.
#include "bev_scene/loop_closure.h"
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/common/io.h>
#include <chrono>
#include <iostream>
#include <map>
#include <optional>
#if BEV_ROS == 2
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
using Odom = nav_msgs::msg::Odometry;
using Cloud = sensor_msgs::msg::PointCloud2;
using Path = nav_msgs::msg::Path;
using Event = std_msgs::msg::Float64MultiArray;
using Pose = geometry_msgs::msg::PoseStamped;
using Msg = Cloud::ConstSharedPtr;
using Node = rclcpp::Node;
using Optr = Odom::ConstSharedPtr;
template<class T> T param(Node& n, const char* k, T val) { return n.declare_parameter<T>(k,val); }
template<class T> int64_t ns(const T& m) { return rclcpp::Time(m.header.stamp).nanoseconds(); }
auto stamp(double t) { return rclcpp::Time(int64_t(std::llround(t*1e9))); }
#else
#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <std_msgs/Float64MultiArray.h>
using Odom = nav_msgs::Odometry;
using Cloud = sensor_msgs::PointCloud2;
using Path = nav_msgs::Path;
using Event = std_msgs::Float64MultiArray;
using Pose = geometry_msgs::PoseStamped;
using Msg = Cloud::ConstPtr;
using Node = ros::NodeHandle;
using Optr = Odom::ConstPtr;
template<class T> T param(Node& n, const char* k, T val) { return n.param<T>(k,val); }
template<class T> int64_t ns(const T& m) { return m.header.stamp.toNSec(); }
auto stamp(double t) { return ros::Time(t); }
#endif

using namespace bev_scene;
struct Frame {
  Optr odom;
  Msg lidar, rgb;
};

template<class Point>
auto decode(const Cloud& msg, const std::string& field) {
  for (const std::string key : {std::string("x"),std::string("y"),std::string("z"),field}) {
    auto it = std::find_if(msg.fields.begin(), msg.fields.end(),
                          [&](const auto& f){ return f.name == key; });
    if (it == msg.fields.end() || it->datatype != 7 || it->offset + 4u > msg.point_step)
      throw std::runtime_error("Expected float32 field " + key);
  }
  if (msg.is_bigendian || size_t(msg.width)*msg.point_step > msg.row_step ||
      size_t(msg.row_step)*msg.height != msg.data.size())
    throw std::runtime_error("Invalid or unsupported PointCloud2 layout");
  auto cloud = typename pcl::PointCloud<Point>::Ptr(new pcl::PointCloud<Point>);
  pcl::fromROSMsg(msg, *cloud);
  auto& pts = cloud->points;
  pts.erase(std::remove_if(pts.begin(), pts.end(), [](const Point& p){
    return !p.getVector3fMap().allFinite();
  }), pts.end());
  if (pts.empty()) throw std::runtime_error("Empty point cloud");
  cloud->width = pts.size();
  cloud->height = 1;
  return cloud;
}

class Adapter {
  std::map<int64_t,Frame> pending;
  int64_t last = -1;
  bool color;
  std::string world;
  std::unique_ptr<loop::LoopClosureModule> engine;
  uint64_t version = 0;
  size_t sent = 0;
public:
  explicit Adapter(Node& n) {
    color = param(n,"use_color",true);
    world = param(n,"world_frame",std::string("camera_init"));
    LoopClosureConfig c;
    c.use_visual_features = color;
    c.fusion_mode = param(n,"fusion_mode",color ? 3 : 1);
    if(c.fusion_mode < 0 || c.fusion_mode > 3)
      throw std::runtime_error("fusion_mode must be 0, 1, 2 or 3");
    c.keyframe_interval = param(n,"keyframe_interval",10);
    c.accumulate_frames = param(n,"accumulate_frames",5);
    if (c.keyframe_interval < 1 || c.accumulate_frames < 1)
      throw std::runtime_error("Frame intervals must be positive");
    auto id = std::chrono::system_clock::now().time_since_epoch().count();
    auto out = param(n,"output_dir",std::string("bev_results/")+std::to_string(id));
    engine.reset(new loop::LoopClosureModule(c,{},out));
    std::cerr << "BEV-Scene output: " << out << std::endl;
  }
  bool usesColor() const { return color; }
  void odom(Optr m) { auto t=ns(*m); if(t>last){pending[t].odom=m; check(t);} }
  void scan(Msg m, bool rgb) {
    auto t=ns(*m);
    if(t<=last) return;
    (rgb ? pending[t].rgb : pending[t].lidar)=m;
    check(t);
  }
  void check(int64_t t) {
    auto& f=pending.at(t);
    if (last < 0) std::cerr << "Sync " << t << " odom=" << bool(f.odom) << " lidar=" << bool(f.lidar) << " rgb=" << bool(f.rgb) << std::endl;
    if(f.odom && f.lidar && (!color || f.rgb)) {
      try {
        if(f.odom->header.frame_id!=world || f.lidar->header.frame_id!=world ||
           (color && f.rgb->header.frame_id!=world))
          throw std::runtime_error("Unexpected frame_id, check world_frame and transforms");
        const auto& p=f.odom->pose.pose;
        const auto& r=p.orientation;
        Eigen::Quaterniond q(r.w,r.x,r.y,r.z);
        FramePose state;
        state.pos_end={p.position.x,p.position.y,p.position.z};
        if(!state.pos_end.allFinite() || !std::isfinite(q.norm()) || q.norm()<1e-9)
          throw std::runtime_error("Invalid odometry");
        state.rot_end=q.normalized().toRotationMatrix();
        auto scan=decode<pcl::PointXYZI>(*f.lidar,"intensity");
        PointCloudXYZI::Ptr geo(new PointCloudXYZI);
        pcl::copyPointCloud(*scan,*geo);
        PointCloudXYZRGB::Ptr rgb;
        if(color) rgb=decode<PointTypeRGB>(*f.rgb,"rgb");
        engine->processColorFrame(state,geo,rgb,t*1e-9);
        last=t;
      } catch(const std::exception& e) { std::cerr<<"Dropped frame: "<<e.what()<<std::endl; }
      pending.erase(pending.begin(),pending.upper_bound(t));
    }
    if(pending.size()>32) {
      static unsigned drops=0;
      if(drops++%100==0) std::cerr<<"Missing synchronized input. Check /cloud_lio, RGB and header stamps.\n";
      pending.erase(pending.begin());
    }
  }
  template<class PublishPath,class PublishLoop>
  void publish(PublishPath path, PublishLoop event) {
    auto v=engine->version();
    if(v==version) return;
    version=v;
    Path msg;
    msg.header.frame_id="map";
    for(const auto& k:engine->keyframes()) {
      Pose p;
      p.header.frame_id="map";
      p.header.stamp=stamp(k.t);
      const auto& t=k.corrected.translation();
      const auto& q=k.corrected.unit_quaternion();
      auto& a=p.pose.position;
      a.x=t.x(); a.y=t.y(); a.z=t.z();
      auto& b=p.pose.orientation;
      b.x=q.x(); b.y=q.y(); b.z=q.z(); b.w=q.w();
      msg.poses.push_back(p);
    }
    if(!msg.poses.empty()) {
      msg.header.stamp=msg.poses.back().header.stamp;
      path(msg);
    }
    auto loops=engine->loops();
    while(sent<loops.size()) {
      const auto& l=loops[sent++];
      Event e;
      e.data={double(l.query_id),double(l.match_id),l.t_query,l.t_match,l.score,
              l.inlier_ratio,l.fitness,l.correction_t,l.correction_r_deg};
      event(e);
    }
  }
};

int main(int argc,char** argv) try {
#if BEV_ROS == 2
  rclcpp::init(argc,argv);
  auto n=std::make_shared<Node>("bev_scene");
  Adapter a(*n);
  auto qos=rclcpp::QoS(32);
  if(param(*n,"best_effort",false)) qos.best_effort();
  auto o=n->create_subscription<Odom>("/aft_mapped_to_init",qos,[&](Optr m){a.odom(m);});
  auto l=n->create_subscription<Cloud>("/cloud_lio",qos,[&](Msg m){a.scan(m,false);});
  rclcpp::Subscription<Cloud>::SharedPtr rgb;
  if(a.usesColor()) rgb=n->create_subscription<Cloud>("/cloud_registered",qos,[&](Msg m){a.scan(m,true);});
  auto p=n->create_publisher<Path>("/bev_scene/path",1);
  auto e=n->create_publisher<Event>("/bev_scene/loop",10);
  auto timer=n->create_wall_timer(std::chrono::milliseconds(100),[&]{
    a.publish([&](const Path& m){p->publish(m);},[&](const Event& m){e->publish(m);});
  });
  rclcpp::spin(n);
  rclcpp::shutdown();
#else
  ros::init(argc,argv,"bev_scene");
  Node n("~");
  Adapter a(n);
  auto o=n.subscribe<Odom>("/aft_mapped_to_init",32,[&](const Optr& m){a.odom(m);});
  auto l=n.subscribe<Cloud>("/cloud_lio",32,[&](const Msg& m){a.scan(m,false);});
  ros::Subscriber rgb;
  if(a.usesColor()) rgb=n.subscribe<Cloud>("/cloud_registered",32,[&](const Msg& m){a.scan(m,true);});
  auto p=n.advertise<Path>("/bev_scene/path",1,true);
  auto e=n.advertise<Event>("/bev_scene/loop",10);
  auto timer=n.createWallTimer(ros::WallDuration(0.1),[&](const ros::WallTimerEvent&){
    a.publish([&](const Path& m){p.publish(m);},[&](const Event& m){e.publish(m);});
  });
  ros::spin();
#endif
  return 0;
} catch(const std::exception& e) {
  std::cerr<<e.what()<<std::endl;
  return 1;
}
