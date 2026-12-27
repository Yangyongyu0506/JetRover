#include <chrono>
#include <cmath>
#include <functional>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "ugv_bringup/base_controller.hpp"

namespace ugv_bringup {

class SerialNode : public rclcpp::Node {
public:
  SerialNode() : Node("serial_node") {
    baudrate_ = this->declare_parameter<int>("baudrate", 115200);
    port_ = this->declare_parameter<std::string>("port", "/dev/ttyTHS1");
    pub_name_imu_ = this->declare_parameter<std::string>("imu_topic", "imu/data_raw");
    pub_name_mag_ = this->declare_parameter<std::string>("mag_topic", "imu/mag");
    pub_name_odomraw_ = this->declare_parameter<std::string>("odomraw_topic", "odom/raw");
    pub_name_vol_ = this->declare_parameter<std::string>("vol_topic", "voltage");
    pub_name_joints_ = this->declare_parameter<std::string>("joints_topic", "joint_states");
    sub_name_vel_ = this->declare_parameter<std::string>("vel_topic", "cmd_vel");
    this->declare_parameter<bool>("use_yaw_pi", true);
    sub_name_lights_ = this->declare_parameter<std::string>("lights_topic", "led_strl");
    sub_name_servos_ = this->declare_parameter<std::string>("servos_topic", "servos");
    do_servo_calib_ = this->declare_parameter<bool>("do_servo_calib", false);
    calib_timeout_sec_ = this->declare_parameter<double>("calib_timeout_sec", 10.0);
    odom_frame_id_ = this->declare_parameter<std::string>("odom_frame_id", "odom");
    base_frame_id_ = this->declare_parameter<std::string>("base_frame_id", "base_footprint");
    sample_period_ms_ = static_cast<double>(
        this->declare_parameter<int>("sample_period_ms", 50));

    if (baudrate_ <= 0) {
      baudrate_ = 115200;
    }
    if (calib_timeout_sec_ <= 0.0) {
      calib_timeout_sec_ = 10.0;
    }
    if (sample_period_ms_ <= 0.0) {
      sample_period_ms_ = 50.0;
    }

    base_ = std::make_unique<BaseController>(port_, baudrate_, this->get_logger());
    if (base_->IsOpen()) {
      base_->SendCommand(nlohmann::json{{"T", 131}, {"cmd", 1}});
      base_->SendCommand(nlohmann::json{{"T", 142}, {"cmd", sample_period_ms_}});
    }

    imu_acce_cov_.fill(0.0);
    imu_gyro_cov_.fill(0.0);
    mag_cov_.fill(0.0);
    LoadCovariances();

    const bool has_gimbal = this->declare_parameter<bool>("has_gimbal", false);
    if (has_gimbal && do_servo_calib_) {
      StartServoCalib();
    }

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
    pub_imu_ = this->create_publisher<sensor_msgs::msg::Imu>(pub_name_imu_, 10);
    pub_mag_ = this->create_publisher<sensor_msgs::msg::MagneticField>(pub_name_mag_, 10);
    pub_odomraw_ = this->create_publisher<nav_msgs::msg::Odometry>(pub_name_odomraw_, 10);
    pub_control_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        "base/motor_control", 10);
    pub_vol_ = this->create_publisher<std_msgs::msg::Float32>(pub_name_vol_, 10);
    if (has_gimbal) {
      pub_joints_ = this->create_publisher<sensor_msgs::msg::JointState>(pub_name_joints_, 10);
    }

    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(sample_period_ms_ / 2.0)),
        std::bind(&SerialNode::TimerCallback, this));

    sub_vel_ = this->create_subscription<geometry_msgs::msg::Twist>(
        sub_name_vel_, 1, std::bind(&SerialNode::VelCallback, this, std::placeholders::_1));
    sub_lights_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
        sub_name_lights_, 1, std::bind(&SerialNode::LightsCallback, this, std::placeholders::_1));
    if (has_gimbal) {
      sub_servos_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
          sub_name_servos_, 1, std::bind(&SerialNode::ServosCallback, this, std::placeholders::_1));
    }

    RCLCPP_INFO(this->get_logger(), "Serial Node has been started.");
  }

  ~SerialNode() {
    if (base_) {
      base_->Stop();
    }
  }

private:
  void LoadCovariances() {
    try {
      std::string cov_path = ament_index_cpp::get_package_share_directory("ugv_bringup") +
                             std::string("/config/covariances.json");
      std::ifstream cov_file(cov_path);
      if (!cov_file.is_open()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to open covariances file: %s", cov_path.c_str());
        return;
      }
      nlohmann::json covs;
      cov_file >> covs;
      if (covs.contains("imu_acce_covariance")) {
        FillCovariance(covs["imu_acce_covariance"], imu_acce_cov_);
      }
      if (covs.contains("imu_gyro_covariance")) {
        FillCovariance(covs["imu_gyro_covariance"], imu_gyro_cov_);
      }
      if (covs.contains("magnetic_field_covariance")) {
        FillCovariance(covs["magnetic_field_covariance"], mag_cov_);
      }
    } catch (const std::exception &e) {
      RCLCPP_ERROR(this->get_logger(), "Failed to load covariances: %s", e.what());
    }
  }

  void StartServoCalib() {
    if (!base_ || !base_->IsOpen()) {
      RCLCPP_WARN(this->get_logger(), "Skipping servo calibration: serial not available.");
      return;
    }
    if (calib_pending_) {
      return;
    }
    RCLCPP_INFO(this->get_logger(),
                "Starting servo calibration. Center servos now; will finalize after timeout.");
    base_->SendCommand(nlohmann::json{{"T", 210}, {"cmd", 0}});
    calib_pending_ = true;
    calib_timer_ = this->create_wall_timer(
        std::chrono::duration<double>(calib_timeout_sec_),
        std::bind(&SerialNode::FinishServoCalib, this));
  }

  void FinishServoCalib() {
    if (!base_ || !base_->IsOpen()) {
      RCLCPP_WARN(this->get_logger(), "Skipping servo calibration finalize: serial not available.");
      return;
    }
    if (!calib_pending_) {
      return;
    }
    base_->SendCommand(nlohmann::json{{"T", 502}, {"id", 1}});
    base_->SendCommand(nlohmann::json{{"T", 502}, {"id", 2}});
    calib_pending_ = false;
    if (calib_timer_) {
      calib_timer_->cancel();
    }
    RCLCPP_INFO(this->get_logger(), "Servo calibration completed.");
  }

  void TimerCallback() {
    if (!base_ || !base_->IsOpen()) {
      return;
    }
    auto base_data_opt = base_->FeedbackData();
    if (!base_data_opt.has_value()) {
      return;
    }
    const auto &base_data = base_data_opt.value();
    if (!base_data.contains("T") || !base_data["T"].is_number_integer() ||
        base_data["T"].get<int>() != 1001) {
      return;
    }
    auto time_now = this->now();
    PublishImu(time_now, base_data);
    PublishMag(time_now, base_data);
    PublishOdomRaw(time_now, base_data);
    PublishControl(time_now, base_data);
    PublishVoltage(base_data);
    if (pub_joints_) {
      PublishJoints(time_now, base_data);
    }
  }

  void PublishImu(const rclcpp::Time &time_now, const nlohmann::json &base_data) {
    sensor_msgs::msg::Imu imu_msg;
    imu_msg.header.stamp = time_now;
    imu_msg.header.frame_id = "base_imu_link";
    imu_msg.linear_acceleration.x = 9.8 * base_data.value("ax", 0.0) / 8192.0;
    imu_msg.linear_acceleration.y = 9.8 * base_data.value("ay", 0.0) / 8192.0;
    imu_msg.linear_acceleration.z = 9.8 * base_data.value("az", 0.0) / 8192.0;
    imu_msg.linear_acceleration_covariance = imu_acce_cov_;
    imu_msg.angular_velocity.x = ToRad(base_data.value("gx", 0.0) / 16.4);
    imu_msg.angular_velocity.y = ToRad(base_data.value("gy", 0.0) / 16.4);
    imu_msg.angular_velocity.z = ToRad(base_data.value("gz", 0.0) / 16.4);
    imu_msg.angular_velocity_covariance = imu_gyro_cov_;
    imu_msg.orientation_covariance[0] = -1;
    pub_imu_->publish(imu_msg);
  }

  void PublishMag(const rclcpp::Time &time_now, const nlohmann::json &base_data) {
    sensor_msgs::msg::MagneticField mag_msg;
    mag_msg.header.stamp = time_now;
    mag_msg.header.frame_id = "base_imu_link";
    mag_msg.magnetic_field.x = base_data.value("mx", 0.0) * 0.15 * 1e-7;
    mag_msg.magnetic_field.y = base_data.value("my", 0.0) * 0.15 * 1e-7;
    mag_msg.magnetic_field.z = base_data.value("mz", 0.0) * 0.15 * 1e-7;
    mag_msg.magnetic_field_covariance = mag_cov_;
    pub_mag_->publish(mag_msg);
  }

  void PublishOdomRaw(const rclcpp::Time &time_now, const nlohmann::json &base_data) {
    nav_msgs::msg::Odometry msg;
    msg.header.stamp = time_now;
    msg.header.frame_id = odom_frame_id_;
    msg.child_frame_id = base_frame_id_;
    msg.pose.pose.position.x = base_data.value("x", 0.0);
    msg.pose.pose.position.y = base_data.value("y", 0.0);
    msg.pose.pose.position.z = 0.0;
    const double yaw = base_data.value("yaw", 0.0);
    msg.pose.pose.orientation.x = 0.0;
    msg.pose.pose.orientation.y = 0.0;
    msg.pose.pose.orientation.z = std::sin(yaw / 2.0);
    msg.pose.pose.orientation.w = std::cos(yaw / 2.0);
    msg.twist.twist.linear.x = base_data.value("vx", 0.0);
    msg.twist.twist.linear.y = 0.0;
    msg.twist.twist.linear.z = 0.0;
    msg.twist.twist.angular.x = 0.0;
    msg.twist.twist.angular.y = 0.0;
    msg.twist.twist.angular.z = base_data.value("wz", 0.0);
    msg.pose.covariance = {1e-3, 0., 0., 0., 0., 0.,
                           0., 1e-3, 0., 0., 0., 0.,
                           0., 0., 1e6, 0., 0., 0.,
                           0., 0., 0., 1e6, 0., 0.,
                           0., 0., 0., 0., 1e6, 0.,
                           0., 0., 0., 0., 0., 1e-3};
    msg.twist.covariance = {1e-3, 0., 0., 0., 0., 0.,
                            0., 1e-3, 0., 0., 0., 0.,
                            0., 0., 1e6, 0., 0., 0.,
                            0., 0., 0., 1e6, 0., 0.,
                            0., 0., 0., 0., 1e6, 0.,
                            0., 0., 0., 0., 0., 1e-3}; 
    pub_odomraw_->publish(msg);
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = time_now;
    t.header.frame_id = odom_frame_id_;
    t.child_frame_id = base_frame_id_;
    t.transform.translation.x = msg.pose.pose.position.x;
    t.transform.translation.y = msg.pose.pose.position.y;
    t.transform.translation.z = msg.pose.pose.position.z;
    t.transform.rotation = msg.pose.pose.orientation;
    tf_broadcaster_->sendTransform(t);
  }

  void PublishControl(const rclcpp::Time &stamp, const nlohmann::json &data) {
    // Older firmware lacks the PI state and wheel targets.
    for (const char *key : {"yp", "tl", "tr", "L", "R"}) {
      if (!data.contains(key) || !data.at(key).is_number()) {
        return;
      }
    }
    if (!data.at("yp").is_number_integer()) {
      return;
    }
    const int mode = data.at("yp").get<int>();
    if (mode < 0 || mode > 2) {
      return;
    }
    using Status = diagnostic_msgs::msg::DiagnosticStatus;
    diagnostic_msgs::msg::DiagnosticArray msg;
    msg.header.stamp = stamp;
    msg.status.resize(1);
    auto &status = msg.status.front();
    status.name = "base/yaw_rate";
    status.hardware_id = "esp32";
    status.level = mode == 1 ? Status::WARN : Status::OK;
    status.message = mode == 2 ? "active" : (mode == 1 ? "fallback" : "bypass");
    auto add = [&status](const char *key, double value) {
      diagnostic_msgs::msg::KeyValue pair;
      pair.key = key;
      pair.value = std::to_string(value);
      status.values.push_back(pair);
    };
    add("left_target_m_s", data.at("tl").get<double>() * 0.001);
    add("right_target_m_s", data.at("tr").get<double>() * 0.001);
    add("left_measured_m_s", data.at("L").get<double>());
    add("right_measured_m_s", data.at("R").get<double>());
    pub_control_->publish(msg);
  }

  void PublishVoltage(const nlohmann::json &base_data) {
    std_msgs::msg::Float32 msg;
    msg.data = static_cast<float>(base_data.value("v", 0.0) / 100.0);
    pub_vol_->publish(msg);
  }

  void PublishJoints(const rclcpp::Time &time_now, const nlohmann::json &base_data) {
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = time_now;
    msg.name = {"pt_base_link_to_pt_link1", "pt_link1_to_pt_link2"};
    msg.position = {ToRad(base_data.value("pan", 0.0)), ToRad(base_data.value("tilt", 0.0))};
    pub_joints_->publish(msg);
  }

  void VelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
    if (!base_ || !base_->IsOpen()) {
      return;
    }
    double vx = msg->linear.x;
    double wz = msg->angular.z;
    if (wz > -0.2 && wz < 0.2) {
      wz = 0.0;
    }
    base_->SendCommand(nlohmann::json{{"T", 13}, {"X", vx}, {"Z", wz},
                                     {"yaw_pi", get_parameter("use_yaw_pi").as_bool()}});
  }

  void LightsCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
    if (msg->data.size() != 2) {
      RCLCPP_ERROR(this->get_logger(), "LED control message must contain exactly two elements.");
      return;
    }
    if (!base_ || !base_->IsOpen()) {
      return;
    }
    base_->SendCommand(nlohmann::json{{"T", 132}, {"IO4", msg->data[0]}, {"IO5", msg->data[1]}});
  }

  void ServosCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
    if (msg->data.size() != 2) {
      RCLCPP_ERROR(this->get_logger(), "Servos control message must contain exactly two elements.");
      return;
    }
    if (!base_ || !base_->IsOpen()) {
      return;
    }
    base_->SendCommand(nlohmann::json{{"T", 134}, {"X", msg->data[0]}, {"Y", msg->data[1]},
                                      {"SX", 600}, {"SY", 600}});
  }

  static constexpr double kPi = 3.14159265358979323846;
  static double ToRad(double degrees) { return degrees * kPi / 180.0; }

  static void FillCovariance(const nlohmann::json &json_array,
                             std::array<double, 9> &target) {
    if (!json_array.is_array() || json_array.size() != target.size()) {
      return;
    }
    for (std::size_t i = 0; i < target.size(); ++i) {
      if (json_array[i].is_number()) {
        target[i] = json_array[i].get<double>();
      }
    }
  }

  int baudrate_{115200};
  std::string port_;
  std::string pub_name_imu_;
  std::string pub_name_mag_;
  std::string pub_name_odomraw_;
  std::string pub_name_vol_;
  std::string pub_name_joints_;
  std::string sub_name_vel_;
  std::string sub_name_lights_;
  std::string sub_name_servos_;
  std::string odom_frame_id_;
  std::string base_frame_id_;
  bool do_servo_calib_{true};
  double calib_timeout_sec_{10.0};
  double sample_period_ms_{50.0};

  std::unique_ptr<BaseController> base_;
  bool calib_pending_{false};
  rclcpp::TimerBase::SharedPtr calib_timer_;
  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
  rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr pub_mag_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odomraw_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pub_control_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_vol_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_joints_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_vel_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr sub_lights_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr sub_servos_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  std::array<double, 9> imu_acce_cov_{};
  std::array<double, 9> imu_gyro_cov_{};
  std::array<double, 9> mag_cov_{};
};
}  // namespace ugv_bringup

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ugv_bringup::SerialNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
