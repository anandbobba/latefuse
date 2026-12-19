// Position of a robot on a plane from odometry and late / wrong / missing position readings.
//
// In : odom (nav_msgs/Odometry)                         only the speeds are used
//      fix  (geometry_msgs/PoseWithCovarianceStamped)   header.stamp = when it was TAKEN
//      imu  (sensor_msgs/Imu)                           only if use_imu is true (turn rate)
// Out: estimate (nav_msgs/Odometry)
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "latefuse/models.hpp"
#include "latefuse/variants.hpp"

using geometry_msgs::msg::PoseWithCovarianceStamped;
using latefuse::PlanarModel;
using nav_msgs::msg::Odometry;

class FilterNode : public rclcpp::Node {
 public:
  FilterNode() : Node("latefuse") {
    model_.speed_noise = declare_parameter("speed_noise", 0.05);  // m/s, one odometry sample
    model_.gyro_noise = declare_parameter("turn_noise", 0.02);    // rad/s, one sample
    model_.input_dt = declare_parameter("input_period", 0.02);    // s, time between samples
    model_.bias_walk = declare_parameter("bias_walk", 1e-10);
    start_bias_ = declare_parameter("start_bias_sigma", 0.01);        // rad/s
    start_heading_ = declare_parameter("start_heading_sigma", 0.3);  // rad
    fix_sigma_ = declare_parameter("fix_sigma", 0.0);  // m; 0 = use the covariance in the message
    frame_ = declare_parameter("world_frame", std::string("map"));
    use_imu_ = declare_parameter("use_imu", false);
    const auto name = declare_parameter("filter", std::string("rewind+soften+restart"));
    const auto* found = std::find_if(std::begin(latefuse::kVariants), std::end(latefuse::kVariants),
                                     [&](const latefuse::Variant& v) { return name == v.name; });
    if (found == std::end(latefuse::kVariants)) throw std::invalid_argument("unknown filter: " + name);
    options_ = found->options();
    options_.history_s = declare_parameter("history", 10.0);  // s, how late a reading may be

    const auto qos = rclcpp::SensorDataQoS();
    odom_ = create_subscription<Odometry>("odom", qos, [this](Odometry::ConstSharedPtr m) { on_odom(*m); });
    fix_ = create_subscription<PoseWithCovarianceStamped>(
        "fix", rclcpp::QoS(50), [this](PoseWithCovarianceStamped::ConstSharedPtr m) { on_fix(*m); });
    if (use_imu_)
      imu_ = create_subscription<sensor_msgs::msg::Imu>(
          "imu", qos, [this](sensor_msgs::msg::Imu::ConstSharedPtr m) { turn_ = m->angular_velocity.z; });
    out_ = create_publisher<Odometry>("estimate", rclcpp::QoS(50));
  }

 private:
  void on_odom(const Odometry& m) {
    const double t = rclcpp::Time(m.header.stamp).seconds();
    const auto& v = m.twist.twist;
    input_ = {v.linear.x, v.linear.y, use_imu_ ? turn_ : v.angular.z};
    child_ = m.child_frame_id;
    if (!filter_) return;  // waits for the first position reading
    if (t < filter_->time() - options_.history_s) {
      RCLCPP_WARN(get_logger(), "Time jumped back. Starting again.");
      filter_.reset();
      return;
    }
    filter_->input(t, input_);

    const auto e = filter_->at(std::max(t, filter_->time()));
    Odometry out;
    out.header.stamp = m.header.stamp;
    out.header.frame_id = frame_;
    out.child_frame_id = child_;
    out.pose.pose.position.x = e.x[0];
    out.pose.pose.position.y = e.x[1];
    out.pose.pose.orientation.z = std::sin(e.x[2] / 2);
    out.pose.pose.orientation.w = std::cos(e.x[2] / 2);
    const int at[3] = {0, 1, 5};  // x, y, yaw in the ROS 6x6 covariance
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) out.pose.covariance[at[r] * 6 + at[c]] = e.P(r, c);
    out.twist = m.twist;
    out.twist.twist.angular.z = input_.gyro - e.x[3];
    out_->publish(out);
    if (filter_->restarts() > restarts_) RCLCPP_WARN(get_logger(), "The position was lost. Filter restarted.");
    restarts_ = filter_->restarts();
  }

  void on_fix(const PoseWithCovarianceStamped& m) {
    const double stamp = rclcpp::Time(m.header.stamp).seconds();
    const auto& p = m.pose.pose.position;
    const auto& c = m.pose.covariance;
    const double sx = fix_sigma_ > 0 ? fix_sigma_ : std::sqrt(c[0]);
    const double sy = fix_sigma_ > 0 ? fix_sigma_ : std::sqrt(c[7]);
    if (!(sx > 0) || !(sy > 0) || !std::isfinite(p.x + p.y + sx + sy)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Position reading without a usable covariance. Set the parameter fix_sigma.");
      return;
    }
    if (!filter_) {
      const auto& q = m.pose.pose.orientation;
      const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
      latefuse::Mat<4, 4> P;
      P(0, 0) = sx * sx;
      P(1, 1) = sy * sy;
      P(2, 2) = start_heading_ * start_heading_;
      P(3, 3) = start_bias_ * start_bias_;
      filter_ = std::make_unique<latefuse::LateFilter<PlanarModel>>(
          model_, stamp, latefuse::Vec<4>{{p.x, p.y, yaw, 0}}, P, input_, options_);
      restarts_ = 0;
      return;
    }
    const double now = std::max(get_clock()->now().seconds(), stamp);
    if (!filter_->measurement({stamp, PlanarModel::Kind::XY, p.x, p.y, sx, sy, 0, 0}, now))
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Position reading is too old (%.2f s). Not used.",
                           now - stamp);
  }

  PlanarModel model_;
  latefuse::Options options_;
  PlanarModel::Input input_;
  std::unique_ptr<latefuse::LateFilter<PlanarModel>> filter_;
  double start_heading_ = 0, start_bias_ = 0, fix_sigma_ = 0, turn_ = 0;
  bool use_imu_ = false;
  int restarts_ = 0;
  std::string frame_, child_;
  rclcpp::Subscription<Odometry>::SharedPtr odom_;
  rclcpp::Subscription<PoseWithCovarianceStamped>::SharedPtr fix_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_;
  rclcpp::Publisher<Odometry>::SharedPtr out_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FilterNode>());
  rclcpp::shutdown();
}
