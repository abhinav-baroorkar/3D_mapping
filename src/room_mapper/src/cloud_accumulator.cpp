// Accumulates point clouds from a stationary LiDAR into a voxel-averaged map.
//
// Subscribes:  /rslidar_points  (sensor_msgs/PointCloud2, XYZI)
// Publishes:   /room_map        (sensor_msgs/PointCloud2, transient_local)
// Services:    /save_map        (std_srvs/Trigger) -> writes PCD + PLY
//              /reset_map       (std_srvs/Trigger) -> clears the map

#include <chrono>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <filesystem>
#include <mutex>
#include <string>
#include <unordered_map>

#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace
{
// Running mean of all points that fell into one voxel.
struct Voxel
{
  double sx = 0.0, sy = 0.0, sz = 0.0, si = 0.0;
  uint32_t n = 0;
};

// Pack signed 3D grid indices into a single 64-bit key (21 bits per axis).
inline uint64_t voxel_key(int ix, int iy, int iz)
{
  constexpr int64_t OFFSET = 1 << 20;
  return (static_cast<uint64_t>(ix + OFFSET) << 42) |
         (static_cast<uint64_t>(iy + OFFSET) << 21) |
         static_cast<uint64_t>(iz + OFFSET);
}
}  // namespace

class CloudAccumulator : public rclcpp::Node
{
public:
  CloudAccumulator() : Node("cloud_accumulator")
  {
    leaf_size_ = declare_parameter("leaf_size", 0.02);
    min_range_ = declare_parameter("min_range", 0.3);
    max_range_ = declare_parameter("max_range", 30.0);
    publish_period_ = declare_parameter("publish_period", 2.0);
    save_dir_ = declare_parameter("save_dir", std::string(std::getenv("HOME") ? std::getenv("HOME") : ".") + "/Robotics/3d_mapping_ws/maps");
    input_topic_ = declare_parameter("input_topic", std::string("/rslidar_points"));

    // Reliable QoS: these ~700 KB messages get fragmented by DDS, and a
    // best-effort subscription drops most of them even on localhost.
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
      std::bind(&CloudAccumulator::cloudCallback, this, std::placeholders::_1));

    auto map_qos = rclcpp::QoS(1).transient_local();
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/room_map", map_qos);

    save_srv_ = create_service<std_srvs::srv::Trigger>(
      "/save_map",
      std::bind(&CloudAccumulator::saveMap, this, std::placeholders::_1, std::placeholders::_2));
    reset_srv_ = create_service<std_srvs::srv::Trigger>(
      "/reset_map",
      std::bind(&CloudAccumulator::resetMap, this, std::placeholders::_1, std::placeholders::_2));

    timer_ = create_wall_timer(
      std::chrono::duration<double>(publish_period_),
      std::bind(&CloudAccumulator::publishMap, this));

    RCLCPP_INFO(get_logger(),
                "Accumulating '%s' into %.0f mm voxels (range %.2f-%.1f m). "
                "Save with: ros2 service call /save_map std_srvs/srv/Trigger",
                input_topic_.c_str(), leaf_size_ * 1000.0, min_range_, max_range_);
  }

private:
  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    const double inv_leaf = 1.0 / leaf_size_;
    const double min_r2 = min_range_ * min_range_;
    const double max_r2 = max_range_ * max_range_;

    sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(*msg, "z");
    sensor_msgs::PointCloud2ConstIterator<float> it_i(*msg, "intensity");

    std::lock_guard<std::mutex> lock(mutex_);
    if (frame_id_.empty()) {
      frame_id_ = msg->header.frame_id;
    }
    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z, ++it_i) {
      const float x = *it_x, y = *it_y, z = *it_z;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      const double r2 = static_cast<double>(x) * x + static_cast<double>(y) * y +
                        static_cast<double>(z) * z;
      if (r2 < min_r2 || r2 > max_r2) {
        continue;
      }
      Voxel & v = map_[voxel_key(static_cast<int>(std::floor(x * inv_leaf)),
                                 static_cast<int>(std::floor(y * inv_leaf)),
                                 static_cast<int>(std::floor(z * inv_leaf)))];
      v.sx += x;
      v.sy += y;
      v.sz += z;
      v.si += *it_i;
      ++v.n;
    }
    ++frames_;
    if (frames_ % 50 == 0) {
      RCLCPP_INFO(get_logger(), "%lu frames accumulated, map has %zu voxels",
                  frames_, map_.size());
    }
  }

  pcl::PointCloud<pcl::PointXYZI>::Ptr buildCloud()
  {
    auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    std::lock_guard<std::mutex> lock(mutex_);
    cloud->reserve(map_.size());
    for (const auto & [key, v] : map_) {
      (void)key;
      pcl::PointXYZI p;
      p.x = static_cast<float>(v.sx / v.n);
      p.y = static_cast<float>(v.sy / v.n);
      p.z = static_cast<float>(v.sz / v.n);
      p.intensity = static_cast<float>(v.si / v.n);
      cloud->push_back(p);
    }
    cloud->is_dense = true;
    return cloud;
  }

  void publishMap()
  {
    if (map_.empty()) {
      return;
    }
    auto cloud = buildCloud();
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*cloud, msg);
    msg.header.stamp = now();
    msg.header.frame_id = frame_id_.empty() ? "rslidar" : frame_id_;
    pub_->publish(msg);
  }

  void saveMap(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    auto cloud = buildCloud();
    if (cloud->empty()) {
      res->success = false;
      res->message = "Map is empty - nothing to save.";
      return;
    }

    std::error_code ec;
    std::filesystem::create_directories(save_dir_, ec);

    char stamp[32];
    std::time_t t = std::time(nullptr);
    std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", std::localtime(&t));
    const std::string base = save_dir_ + "/room_map_" + stamp;

    if (pcl::io::savePCDFileBinary(base + ".pcd", *cloud) != 0) {
      res->success = false;
      res->message = "Failed to write " + base + ".pcd";
      return;
    }
    pcl::io::savePLYFileBinary(base + ".ply", *cloud);

    res->success = true;
    res->message = "Saved " + std::to_string(cloud->size()) + " points to " +
                   base + ".pcd (+ .ply)";
    RCLCPP_INFO(get_logger(), "%s", res->message.c_str());
  }

  void resetMap(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    map_.clear();
    frames_ = 0;
    res->success = true;
    res->message = "Map cleared.";
    RCLCPP_INFO(get_logger(), "Map cleared.");
  }

  double leaf_size_, min_range_, max_range_, publish_period_;
  std::string save_dir_, input_topic_, frame_id_;
  std::unordered_map<uint64_t, Voxel> map_;
  uint64_t frames_ = 0;
  std::mutex mutex_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_srv_, reset_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CloudAccumulator>());
  rclcpp::shutdown();
  return 0;
}
