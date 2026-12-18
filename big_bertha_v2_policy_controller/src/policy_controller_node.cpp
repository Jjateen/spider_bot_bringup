// ROS 2 deployment of the selected Big Bertha v2 ONNX policy.
#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <array>
#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/twist.hpp>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
// Recorded articulation order from the selected training run's gait data.
const std::array<std::string, 12> kJoints = {
  "left_front_hip_yaw",    "left_rear_hip_yaw",      "right_front_hip_yaw",
  "right_rear_hip_yaw",    "left_front_hip_pitch",   "left_rear_hip_pitch",
  "right_front_hip_pitch", "right_rear_hip_pitch",   "left_front_knee_pitch",
  "left_rear_knee_pitch",  "right_front_knee_pitch", "right_rear_knee_pitch"};
const std::array<float, 12> kDefault = {-0.61F, 0.63F, -0.51F,  0.47F,   -0.097F, -0.104F,
                                        0.098F, 0.06F, -0.061F, -0.078F, -0.066F, -0.037F};
constexpr double kPi = 3.14159265358979323846;
bool is_finite(double x) { return std::isfinite(x); }
}  // namespace

class PolicyController : public rclcpp::Node
{
public:
  PolicyController()
  : Node("big_bertha_v2_policy_controller"), env_(ORT_LOGGING_LEVEL_WARNING, "bertha_v2")
  {
    const auto share =
      ament_index_cpp::get_package_share_directory("big_bertha_v2_policy_controller");
    const auto model = declare_parameter<std::string>("model_path", share + "/models/policy.onnx");
    const double rate = declare_parameter<double>("policy_rate_hz", 50.0);
    scale_ = declare_parameter<double>("action_scale", 0.42);
    clip_ = declare_parameter<double>("action_clip", 1.0);
    timeout_ = declare_parameter<double>("input_timeout_sec", 0.5);
    command_timeout_ = declare_parameter<double>("command_timeout_sec", 0.5);
    rcl_interfaces::msg::ParameterDescriptor switch_mode;
    switch_mode.description =
      "Require switch messages and feed their values to the policy. "
      "Disable only for models trained with zeroed switch inputs.";
    switch_mode.read_only = true;
    use_foot_switches_ = declare_parameter<bool>("use_foot_switches", true, switch_mode);
    heading_hold_ = declare_parameter<bool>("heading_hold", true);
    heading_kp_ = declare_parameter<double>("heading_kp", 1.5);
    heading_max_ = declare_parameter<double>("heading_max", 0.3);
    if (
      !is_finite(rate) || rate <= 0 || !is_finite(scale_) || scale_ <= 0 || !is_finite(clip_) ||
      clip_ <= 0 || !is_finite(timeout_) || timeout_ <= 0 || !is_finite(command_timeout_) ||
      command_timeout_ <= 0 || !is_finite(heading_kp_) || heading_kp_ < 0 ||
      !is_finite(heading_max_) || heading_max_ < 0 || heading_max_ > .5) {
      throw std::runtime_error("Invalid policy rate, scale, clip, or timeout");
    }
    period_ = 1.0 / rate;

    // The graph embeds its normalization. Inputs must be raw training observations.
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    session_ = std::make_unique<Ort::Session>(env_, model.c_str(), options);
    Ort::AllocatorWithDefaultOptions allocator;
    auto in_name = session_->GetInputNameAllocated(0, allocator);
    auto out_name = session_->GetOutputNameAllocated(0, allocator);
    // Keep type-info owners alive while inspecting their tensor metadata.
    const auto in_type = session_->GetInputTypeInfo(0);
    const auto out_type = session_->GetOutputTypeInfo(0);
    const auto in_info = in_type.GetTensorTypeAndShapeInfo();
    const auto out_info = out_type.GetTensorTypeAndShapeInfo();
    if (
      session_->GetInputCount() != 1 || session_->GetOutputCount() != 1 ||
      std::string(in_name.get()) != "obs" || std::string(out_name.get()) != "actions" ||
      in_info.GetShape() != std::vector<int64_t>{1, 56} ||
      out_info.GetShape() != std::vector<int64_t>{1, 12} ||
      in_info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
      out_info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
      throw std::runtime_error("Policy must have float obs [1,56] and actions [1,12]");
    }

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
        if (!is_finite(m->linear.x) || !is_finite(m->linear.y) || !is_finite(m->angular.z)) {
          return;
        }
        // Keep keyboard defaults inside the ranges used to train this policy.
        command_ = {
          static_cast<float>(std::clamp(m->linear.x, -0.15, 0.40)),
          static_cast<float>(std::clamp(m->linear.y, -0.05, 0.05)),
          static_cast<float>(std::clamp(m->angular.z, -0.5, 0.5))};
        cmd_time_ = now().seconds();
        have_cmd_ = true;
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        const auto & v = m->twist.twist.linear;
        const auto & q = m->pose.pose.orientation;
        const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
        if (
          !is_finite(v.x) || !is_finite(v.y) || !is_finite(v.z) || !is_finite(norm) ||
          norm < 1e-6 || m->child_frame_id != "base_link") {
          return;
        }
        const double x = q.x / norm, y = q.y / norm, z = q.z / norm, w = q.w / norm;
        yaw_ = std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
        velocity_ = {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
        odom_time_ = now().seconds();
        have_odom_ = true;
      });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/imu", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        const auto & q = m->orientation;
        const auto & w = m->angular_velocity;
        const double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
        if (
          !is_finite(n) || n < 1e-6 || !is_finite(w.x) || !is_finite(w.y) || !is_finite(w.z) ||
          m->orientation_covariance[0] < 0 || m->angular_velocity_covariance[0] < 0) {
          return;
        }
        const double x = q.x / n, y = q.y / n, z = q.z / n, a = q.w / n;
        gravity_ = {
          static_cast<float>(-2 * (x * z - a * y)), static_cast<float>(-2 * (y * z + a * x)),
          static_cast<float>(-1 + 2 * (x * x + y * y))};
        angular_ = {static_cast<float>(w.x), static_cast<float>(w.y), static_cast<float>(w.z)};
        imu_time_ = now().seconds();
        have_imu_ = true;
      });
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
        if (m->name.size() != m->position.size() || m->name.size() != m->velocity.size()) {
          return;
        }
        std::array<float, 12> pos{}, vel{};
        for (size_t i = 0; i < kJoints.size(); ++i) {
          auto it = std::find(m->name.begin(), m->name.end(), kJoints[i]);
          if (it == m->name.end() || std::count(m->name.begin(), m->name.end(), kJoints[i]) != 1) {
            return;
          }
          const auto j = static_cast<size_t>(it - m->name.begin());
          if (!is_finite(m->position[j]) || !is_finite(m->velocity[j])) {
            return;
          }
          pos[i] = static_cast<float>(m->position[j]);
          vel[i] = static_cast<float>(m->velocity[j]);
        }
        joint_pos_ = pos;
        joint_vel_ = vel;
        joint_time_ = now().seconds();
        have_joints_ = true;
      });
    // When disabled, leave the four ONNX switch slots at their initialized zeros.
    if (use_foot_switches_) {
      const std::array<std::string, 4> topics = {
        "/foot_contacts/front_right", "/foot_contacts/front_left", "/foot_contacts/rear_left",
        "/foot_contacts/rear_right"};
      for (size_t i = 0; i < topics.size(); ++i) {
        contact_subs_[i] = create_subscription<std_msgs::msg::Bool>(
          topics[i], 10, [this, i](std_msgs::msg::Bool::ConstSharedPtr m) {
            // ONNX accepts floats, so encode the Boolean as exactly 0.0 or 1.0.
            contacts_[i] = m->data ? 1.0F : 0.0F;
            contact_time_[i] = now().seconds();
            have_contacts_[i] = true;
          });
      }
    }
    publisher_ = create_publisher<sensor_msgs::msg::JointState>("/joint_commands", 10);
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(period_), [this]() { step(); });
    RCLCPP_INFO(
      get_logger(), "Loaded v2 policy %s; foot switch inputs %s", model.c_str(),
      use_foot_switches_ ? "required" : "zeroed");
  }

private:
  bool fresh(bool have, double stamp, double t) const
  {
    return have && t >= stamp && t - stamp <= timeout_;
  }
  void step()
  {
    const double t = now().seconds();
    if (last_time_ >= 0 && t < last_time_) {
      previous_.fill(0);
      phase_ = 0;
      have_cmd_ = have_odom_ = have_imu_ = have_joints_ = false;
      have_contacts_.fill(false);
      heading_latched_ = false;
      gait_started_ = false;
      std::copy(kDefault.begin(), kDefault.end(), last_target_.begin());
    }
    last_time_ = t;
    if (
      !fresh(have_odom_, odom_time_, t) || !fresh(have_imu_, imu_time_, t) ||
      !fresh(have_joints_, joint_time_, t)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Waiting for fresh odom, IMU, and joint states");
      return;
    }
    // Switch-free policies still require fresh odometry, IMU, and joint state.
    if (use_foot_switches_) {
      for (size_t i = 0; i < have_contacts_.size(); ++i) {
        if (!fresh(have_contacts_[i], contact_time_[i], t)) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for fresh foot contacts");
          return;
        }
      }
    }
    auto cmd = command_;
    if (!have_cmd_ || t < cmd_time_ || t - cmd_time_ > command_timeout_) {
      cmd.fill(0);
    }
    // Start from the standing pose. Once walking begins, let the trained
    // policy handle zero commands and gait transitions continuously.
    if (std::abs(cmd[0]) >= 1e-4 || std::abs(cmd[1]) >= 1e-4 || std::abs(cmd[2]) >= 1e-4) {
      gait_started_ = true;
    }
    if (!gait_started_) {
      sensor_msgs::msg::JointState target;
      target.header.stamp = now();
      target.name.assign(kJoints.begin(), kJoints.end());
      target.position.resize(kDefault.size());
      // Avoid an abrupt jump from a moving gait to the standing pose.
      for (size_t j = 0; j < kDefault.size(); ++j) {
        const double delta = std::clamp(
          static_cast<double>(kDefault[j]) - last_target_[j], -1.0 * period_, 1.0 * period_);
        last_target_[j] += delta;
        target.position[j] = last_target_[j];
      }
      previous_.fill(0.0F);
      phase_ = 0.0;
      heading_latched_ = false;
      publisher_->publish(target);
      return;
    }
    // With no requested turn, hold the heading at which translation began.
    // Explicit teleop turns pass through unchanged and establish a new heading.
    if (
      heading_hold_ && std::abs(cmd[2]) < .02F &&
      (std::abs(cmd[0]) > .01F || std::abs(cmd[1]) > .01F)) {
      if (!heading_latched_) {
        heading_target_ = yaw_;
        heading_latched_ = true;
      }
      const double error =
        std::atan2(std::sin(heading_target_ - yaw_), std::cos(heading_target_ - yaw_));
      cmd[2] = static_cast<float>(std::clamp(heading_kp_ * error, -heading_max_, heading_max_));
    } else {
      heading_latched_ = false;
    }
    std::array<float, 56> obs{};
    size_t i = 0;
    auto append = [&obs, &i](const auto & v) {
      for (auto x : v) {
        obs[i++] = x;
      }
    };
    append(velocity_);
    append(angular_);
    append(gravity_);
    append(cmd);
    append(joint_pos_);
    append(joint_vel_);
    append(previous_);
    for (double offset : {0.0, 0.5, 0.25, 0.75}) {
      obs[i++] = static_cast<float>(std::sin(2 * kPi * (phase_ + offset)));
    }
    append(contacts_);
    try {
      const std::array<int64_t, 2> shape{1, 56};
      auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
      auto tensor =
        Ort::Value::CreateTensor<float>(memory, obs.data(), obs.size(), shape.data(), shape.size());
      const char * inputs[] = {"obs"};
      const char * outputs[] = {"actions"};
      auto result = session_->Run(Ort::RunOptions{nullptr}, inputs, &tensor, 1, outputs, 1);
      const float * actions = result[0].GetTensorData<float>();
      sensor_msgs::msg::JointState target;
      target.header.stamp = now();
      target.name.assign(kJoints.begin(), kJoints.end());
      target.position.resize(12);
      std::array<float, 12> clipped{};
      for (size_t j = 0; j < 12; ++j) {
        if (!is_finite(actions[j])) {
          throw std::runtime_error("Policy returned non-finite actions");
        }
        clipped[j] = static_cast<float>(std::clamp(static_cast<double>(actions[j]), -clip_, clip_));
        target.position[j] = kDefault[j] + scale_ * clipped[j];
        last_target_[j] = target.position[j];
      }
      previous_ = clipped;
      const double boost = std::min(
        2.1, 1.0 + 0.8 * std::min(std::abs(cmd[2]) / 0.4, 1.0) +
               1.1 * std::min(std::abs(cmd[0]) / 0.3, 1.0));
      phase_ = std::fmod(phase_ + 0.667 * boost * period_, 1.0);
      publisher_->publish(target);
    } catch (const std::exception & e) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "Policy inference failed: %s", e.what());
    }
  }
  Ort::Env env_;
  std::unique_ptr<Ort::Session> session_;
  double period_{}, scale_{}, clip_{}, timeout_{}, command_timeout_{}, phase_{}, last_time_{-1};
  double yaw_{}, heading_target_{}, heading_kp_{}, heading_max_{};
  bool heading_hold_{true}, heading_latched_{false}, gait_started_{false};
  bool use_foot_switches_{true};
  double cmd_time_{}, odom_time_{}, imu_time_{}, joint_time_{};
  std::array<double, 4> contact_time_{};
  bool have_cmd_{false}, have_odom_{false}, have_imu_{false}, have_joints_{false};
  std::array<bool, 4> have_contacts_{};
  std::array<float, 3> command_{}, velocity_{}, angular_{}, gravity_{};
  std::array<float, 4> contacts_{};
  std::array<float, 12> joint_pos_{}, joint_vel_{}, previous_{};
  std::array<double, 12> last_target_ = [] {
    std::array<double, 12> result{};
    std::copy(kDefault.begin(), kDefault.end(), result.begin());
    return result;
  }();
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  std::array<rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr, 4> contact_subs_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<PolicyController>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("policy"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
