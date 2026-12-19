// Makes a position sensor worse on purpose: late, wrong or missing.
// Put it between the sensor and ANY localisation node to see how that node reacts.
//
// In : fix_in     Out: fix_out     (geometry_msgs/PoseWithCovarianceStamped)
// The time stamp is not changed, so a good filter can see that the reading is late.
#include <chrono>
#include <deque>
#include <memory>
#include <random>
#include <utility>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

using geometry_msgs::msg::PoseWithCovarianceStamped;

class FaultNode : public rclcpp::Node {
 public:
  FaultNode() : Node("latefuse_faults") {
    // All can be changed while running: ros2 param set /latefuse_faults delay 0.5
    declare_parameter("delay", 0.0);       // s
    declare_parameter("wrong", 0.0);       // share of readings, 0 to 1
    declare_parameter("wrong_size", 5.0);  // m
    declare_parameter("lost", 0.0);        // share of readings, 0 to 1
    random_.seed(static_cast<unsigned>(declare_parameter("seed", 1)));
    out_ = create_publisher<PoseWithCovarianceStamped>("fix_out", rclcpp::QoS(50));
    in_ = create_subscription<PoseWithCovarianceStamped>(
        "fix_in", rclcpp::QoS(50), [this](PoseWithCovarianceStamped::ConstSharedPtr m) { on_fix(*m); });
    timer_ = create_wall_timer(std::chrono::milliseconds(5), [this] {
      while (!waiting_.empty() && waiting_.front().first <= now()) {
        out_->publish(waiting_.front().second);
        waiting_.pop_front();
      }
    });
  }

 private:
  void on_fix(PoseWithCovarianceStamped m) {
    std::uniform_real_distribution<double> share(0, 1), side(-1, 1);
    if (share(random_) < get_parameter("lost").as_double()) return;
    if (share(random_) < get_parameter("wrong").as_double()) {
      const double size = get_parameter("wrong_size").as_double();
      m.pose.pose.position.x += size * side(random_);
      m.pose.pose.position.y += size * side(random_);
    }
    waiting_.emplace_back(now() + rclcpp::Duration::from_seconds(get_parameter("delay").as_double()), m);
  }

  std::mt19937 random_;
  std::deque<std::pair<rclcpp::Time, PoseWithCovarianceStamped>> waiting_;
  rclcpp::Publisher<PoseWithCovarianceStamped>::SharedPtr out_;
  rclcpp::Subscription<PoseWithCovarianceStamped>::SharedPtr in_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FaultNode>());
  rclcpp::shutdown();
}
