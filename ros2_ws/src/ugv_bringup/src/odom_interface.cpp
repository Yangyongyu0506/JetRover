#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

namespace ugv_bringup {

// Only this node owns odom -> base_footprint. Pick one trajectory at startup:
// switching between divergent origins while driving would introduce a pose jump.
class OdomInterface : public rclcpp::Node {
  using Odom = nav_msgs::msg::Odometry;

public:
  OdomInterface() : Node("odom_interface"), tf_(this) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    const auto source = declare_parameter<std::string>("odom_source", "raw", descriptor);
    if (source != "raw" && source != "fused") {
      throw std::invalid_argument("odom_source must be raw or fused");
    }
    output_ = create_publisher<Odom>("odom", rclcpp::QoS(10).reliable());
    input_ = create_subscription<Odom>(
        "odom/" + source, rclcpp::QoS(12).best_effort(),
        [this](Odom::ConstSharedPtr msg) { Forward(*msg); });
    if (std::string(input_->get_topic_name()) == output_->get_topic_name()) {
      throw std::invalid_argument("Odometry input and output resolve to the same topic");
    }
    RCLCPP_INFO(get_logger(), "%s -> %s and TF odom -> base_footprint",
                input_->get_topic_name(), output_->get_topic_name());
  }

private:
  static bool ValidState(const Odom &msg) {
    const auto &p = msg.pose.pose.position;
    const auto &q = msg.pose.pose.orientation;
    const auto &v = msg.twist.twist.linear;
    const auto &w = msg.twist.twist.angular;
    const auto finite = [](double x) { return std::isfinite(x); };
    for (double x : {p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z}) {
      if (!finite(x)) {
        return false;
      }
    }
    return std::abs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1.0) < 0.002 &&
           std::all_of(msg.pose.covariance.begin(), msg.pose.covariance.end(), finite) &&
           std::all_of(msg.twist.covariance.begin(), msg.twist.covariance.end(), finite);
  }

  void Forward(const Odom &msg) {
    const auto &t = msg.header.stamp;
    if (msg.header.frame_id != "odom" || msg.child_frame_id != "base_footprint" ||
        t.sec < 0 || t.nanosec >= 1000000000U || !ValidState(msg)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Invalid odometry frames or data");
      return;
    }
    const int64_t stamp = rclcpp::Time(t).nanoseconds();
    const int64_t current = now().nanoseconds();
    if (current < last_clock_ && get_clock()->ros_time_is_active()) {
      last_stamp_ = 0;  // A bag seek starts a new simulated trajectory.
    }
    last_clock_ = current;
    // Allow a small /clock scheduling skew. Never re-stamp stale data as fresh.
    const int64_t age = current - stamp;
    if (current <= 0 || stamp <= last_stamp_ || age < -20'000'000 || age >= 250'000'000) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Dropping stale, future or non-increasing odometry");
      return;
    }
    last_stamp_ = stamp;
    geometry_msgs::msg::TransformStamped transform;
    transform.header = msg.header;
    transform.child_frame_id = msg.child_frame_id;
    const auto &pose = msg.pose.pose;
    transform.transform.translation.x = pose.position.x;
    transform.transform.translation.y = pose.position.y;
    transform.transform.translation.z = pose.position.z;
    transform.transform.rotation = pose.orientation;
    tf_.sendTransform(transform);
    output_->publish(msg);
  }

  tf2_ros::TransformBroadcaster tf_;
  rclcpp::Publisher<Odom>::SharedPtr output_;
  rclcpp::Subscription<Odom>::SharedPtr input_;
  int64_t last_clock_{0};
  int64_t last_stamp_{0};
};
}  // namespace ugv_bringup

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<ugv_bringup::OdomInterface>());
  } catch (const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("odom_interface"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
