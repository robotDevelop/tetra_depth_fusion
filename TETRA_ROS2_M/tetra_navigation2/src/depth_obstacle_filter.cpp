#include <Eigen/Geometry>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tetra_navigation2/ground_plane.hpp"

class DepthObstacleFilter : public rclcpp::Node
{
public:
  DepthObstacleFilter() : Node("depth_obstacle_filter")
  {
    frame_ = declare_parameter("ground_frame", "base_footprint");
    min_height_ = declare_parameter("min_obstacle_height", 0.025);
    max_height_ = declare_parameter("max_obstacle_height", 0.60);
    tolerance_ = declare_parameter("ground_distance_threshold", 0.008);
    max_tilt_ = declare_parameter("max_ground_tilt_deg", 15.0) * std::acos(-1.0) / 180.0;
    min_fraction_ = declare_parameter("min_ground_inlier_fraction", 0.30);
    max_range_ = declare_parameter("max_range", 3.0);
    const auto clearing_limit = declare_parameter("max_clearing_points", 32000);
    const double rate = declare_parameter("max_processing_rate", 10.0);
    if (min_height_ <= 0 || max_height_ <= min_height_ || tolerance_ <= 0 ||
      tolerance_ >= min_height_ || max_tilt_ <= 0 || max_tilt_ >= std::acos(-1.0) / 4 ||
      min_fraction_ <= 0 || min_fraction_ > 1 || max_range_ <= 0 || rate <= 0 ||
      clearing_limit <= 0)
    {
      throw std::invalid_argument("Invalid depth ground-filter parameters");
    }
    max_clearing_points_ = static_cast<size_t>(clearing_limit);
    interval_ = std::chrono::duration<double>(1.0 / rate);
    tf_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_);
    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    obstacles_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/camera1/depth/obstacle_points", qos);
    clearing_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/camera1/depth/clearing_points", qos);
    plane_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
      "/camera1/depth/ground_plane", qos);
    input_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/camera1/depth/color/points", qos,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {process(*msg);});
  }

private:
  using Points = std::vector<Eigen::Vector3d>;

  sensor_msgs::msg::PointCloud2 makeCloud(
    const std_msgs::msg::Header & header, const Points & points)
  {
    sensor_msgs::msg::PointCloud2 output;
    output.header = header;  // Retain optical frame AND acquisition stamp for ray origins/TF.
    output.height = 1;
    output.is_dense = true;
    sensor_msgs::PointCloud2Modifier modifier(output);
    modifier.setPointCloud2Fields(3, "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> x(output, "x"), y(output, "y"), z(output, "z");
    for (const auto & point : points) {
      *x = point.x(); *y = point.y(); *z = point.z();
      ++x; ++y; ++z;
    }
    return output;
  }

  void process(const sensor_msgs::msg::PointCloud2 & msg)
  {
    const auto now = std::chrono::steady_clock::now();
    if (now - last_processed_ < interval_) {return;}
    last_processed_ = now;
    try {
      const auto transform = tf_->lookupTransform(
        frame_, msg.header.frame_id, rclcpp::Time(msg.header.stamp),
        rclcpp::Duration::from_seconds(0.05)).transform;
      const auto & q = transform.rotation;
      const Eigen::Matrix3d rotation = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
      const Eigen::Vector3d translation(
        transform.translation.x, transform.translation.y, transform.translation.z);
      Points sensor, robot, ground;
      const size_t count = static_cast<size_t>(msg.width) * msg.height;
      sensor.reserve(count); robot.reserve(count);
      sensor_msgs::PointCloud2ConstIterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z");
      for (; x != x.end(); ++x, ++y, ++z) {
        const Eigen::Vector3d point(*x, *y, *z);
        if (!point.allFinite() || point.squaredNorm() < 0.01 ||
          point.squaredNorm() > max_range_ * max_range_) {continue;}
        const Eigen::Vector3d base = rotation * point + translation;
        sensor.push_back(point); robot.push_back(base);
        if (base.x() >= 0.35 && base.x() <= 2.0 && std::abs(base.y()) <= 1.0 &&
          base.z() >= -0.15 && base.z() <= 0.10)
        {
          ground.push_back(base);
        }
      }
      if (ground.size() > 3000) {
        Points sample; sample.reserve(3000);
        for (size_t i = 0; i < 3000; ++i) {
          sample.push_back(ground[i * ground.size() / 3000]);
        }
        ground.swap(sample);
      }
      const auto floor = tetra_navigation2::fitGroundPlane(
        ground, tolerance_, max_tilt_, min_fraction_);
      if (!floor.valid) {
        // Do not publish "clear" observations when the floor reference is lost.
        // The costmaps' expected_update_rate then marks the source as stale.
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
          "Insufficient floor support; depth observations paused (%zu candidates)", ground.size());
        return;
      }
      Points obstacles, clear;
      // Bound clearing bandwidth while retaining all obstacle-marking points.
      // Sparse inputs are kept intact; dense camera clouds are sampled evenly.
      const size_t clearing_stride = std::max<size_t>(
        1, (sensor.size() + max_clearing_points_ - 1) / max_clearing_points_);
      clear.reserve(sensor.size() / clearing_stride + 1);
      for (size_t i = 0; i < robot.size(); ++i) {
        const double height = floor.height(robot[i]);
        if (height >= min_height_ && height <= max_height_) {obstacles.push_back(sensor[i]);}
        // Keep observed ground and obstacle endpoints for raytracing.
        if (i % clearing_stride == 0) {clear.push_back(sensor[i]);}
      }
      obstacles_->publish(makeCloud(msg.header, obstacles));
      clearing_->publish(makeCloud(msg.header, clear));
      geometry_msgs::msg::Vector3Stamped coefficients;
      coefficients.header = msg.header; coefficients.header.frame_id = frame_;
      // Ground equation in ground_frame: z = a*x + b*y + c.
      coefficients.vector.x = -floor.normal.x() / floor.normal.z();
      coefficients.vector.y = -floor.normal.y() / floor.normal.z();
      coefficients.vector.z = -floor.offset / floor.normal.z();
      plane_->publish(coefficients);
    } catch (const std::exception & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
        "Depth observation unavailable: %s", error.what());
    }
  }

  std::string frame_;
  double min_height_, max_height_, tolerance_, max_tilt_, min_fraction_, max_range_;
  size_t max_clearing_points_;
  std::chrono::duration<double> interval_;
  std::chrono::steady_clock::time_point last_processed_{};
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr input_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacles_, clearing_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr plane_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DepthObstacleFilter>());
  rclcpp::shutdown();
  return 0;
}
