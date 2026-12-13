#include "isaac_sim_hardware/isaac_sim_imu.hpp"

#include <algorithm>
#include <chrono>
#include <limits>

#include <pluginlib/class_list_macros.hpp>

namespace isaac_sim_hardware
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace
{
// imu_sensor_broadcaster's names, in the order of the values.
const std::array<std::string, 10> kNames = {
  "orientation.x", "orientation.y", "orientation.z", "orientation.w",
  "angular_velocity.x", "angular_velocity.y", "angular_velocity.z",
  "linear_acceleration.x", "linear_acceleration.y", "linear_acceleration.z"};
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr std::size_t kMaxSamples = 64;
constexpr int64_t kStampSlack = 1000000;      // ns: half a physics step and less
// At most this long for the IMU of the cycle's step. Isaac publishes it with the joints after the
// step, straight to here, while the joints go through motor_model_node: it is mostly here first.
constexpr auto kSampleWait = std::chrono::milliseconds(10);
}  // namespace

CallbackReturn IsaacSimImu::on_init(const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SensorInterface::on_init(params) != CallbackReturn::SUCCESS) {return CallbackReturn::ERROR;}
  const auto & hw = info_.hardware_parameters;
  try {
    if (hw.count("topic_prefix")) {prefix_ = hw.at("topic_prefix");}
    if (hw.count("state_timeout")) {state_timeout_ = std::stod(hw.at("state_timeout"));}
    if (hw.count("step_wait")) {step_wait_ = std::stod(hw.at("step_wait"));}
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "invalid parameter: %s", e.what());
    return CallbackReturn::ERROR;
  }
  if (info_.sensors.size() != 1) {
    RCLCPP_ERROR(get_logger(), "expected one <sensor>, got %zu", info_.sensors.size());
    return CallbackReturn::ERROR;
  }
  for (const auto & si : info_.sensors[0].state_interfaces) {
    if (std::find(kNames.begin(), kNames.end(), si.name) == kNames.end()) {
      RCLCPP_ERROR(get_logger(), "unsupported IMU state interface '%s'", si.name.c_str());
      return CallbackReturn::ERROR;
    }
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn IsaacSimImu::on_configure(const rclcpp_lifecycle::State &)
{
  const std::string sensor = info_.sensors[0].name;
  for (std::size_t i = 0; i < kNumValues; ++i) {
    const std::string name = sensor + "/" + kNames[i];
    handles_[i] = has_state(name) ? get_state_interface_handle(name) : nullptr;
  }
  stop();
  bridge_ = IsaacBridge::acquire(prefix_);
  bridge_->configure(info_.rw_rate, step_wait_);
  node_ = std::make_shared<rclcpp::Node>("isaac_sim_imu");
  const std::string topic = prefix_ + "/imu";
  sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
    topic, rclcpp::SensorDataQoS().keep_last(kMaxSamples), [this](const sensor_msgs::msg::Imu & m) {
      const int64_t ns = static_cast<int64_t>(m.header.stamp.sec) * 1000000000 + m.header.stamp.nanosec;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!samples_.empty() && ns < samples_.back().ns) {samples_.clear();}  // Stop and Play
        samples_.push_back(Sample{ns, {m.orientation.x, m.orientation.y, m.orientation.z,
            m.orientation.w, m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z}});
        if (samples_.size() > kMaxSamples) {samples_.pop_front();}
        last_time_ = node_->now();
        have_ = true;
      }
      arrived_.notify_all();
    });
  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  spin_thread_ = std::thread([this] {executor_->spin();});
  RCLCPP_INFO(get_logger(), "%s: reading %s (the scene's IMU)", sensor.c_str(), topic.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn IsaacSimImu::on_cleanup(const rclcpp_lifecycle::State &)
{
  stop();
  return CallbackReturn::SUCCESS;
}

IsaacSimImu::~IsaacSimImu()
{
  stop();
}

void IsaacSimImu::stop()
{
  if (executor_) {executor_->cancel();}
  if (spin_thread_.joinable()) {spin_thread_.join();}
  executor_.reset();
  sub_.reset();
  node_.reset();
  bridge_.reset();
  std::lock_guard<std::mutex> lock(mutex_);
  samples_.clear();
  have_ = false;
}

return_type IsaacSimImu::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  const int64_t ns = bridge_ ? bridge_->sync(cycle_) : -1;   // the cycle's step
  Values values;
  values.fill(kNaN);
  bool fresh;
  {
    std::unique_lock<std::mutex> lock(mutex_);
    fresh = have_ && node_ && (node_->now() - last_time_).seconds() <= state_timeout_;
    if (fresh && ns >= 0) {
      arrived_.wait_for(lock, kSampleWait, [&] {return samples_.back().ns >= ns - kStampSlack;});
    }
    if (fresh) {
      // The step's IMU, else the newest before it, else the oldest after it.
      auto pick = samples_.begin();
      if (ns >= 0) {
        for (auto it = samples_.begin(); it != samples_.end() && it->ns <= ns + kStampSlack; ++it) {
          pick = it;
        }
      } else {
        pick = std::prev(samples_.end());
      }
      values = pick->values;
      samples_.erase(samples_.begin(), pick);
    }
  }
  if (!fresh) {
    if (!timeout_logged_) {
      RCLCPP_WARN(
        get_logger(), "no IMU on %s/imu%s: publishing NaN (is the scene playing?)", prefix_.c_str(),
        have_ ? " lately" : " yet");
      timeout_logged_ = true;
    }
  } else if (timeout_logged_) {
    RCLCPP_INFO(get_logger(), "IMU back on %s/imu", prefix_.c_str());
    timeout_logged_ = false;
  }
  for (std::size_t i = 0; i < kNumValues; ++i) {
    if (handles_[i]) {std::ignore = set_state(handles_[i], values[i], false);}
  }
  return return_type::OK;
}

}  // namespace isaac_sim_hardware

PLUGINLIB_EXPORT_CLASS(isaac_sim_hardware::IsaacSimImu, hardware_interface::SensorInterface)
