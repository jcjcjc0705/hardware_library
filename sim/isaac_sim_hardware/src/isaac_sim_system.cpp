#include "isaac_sim_hardware/isaac_sim_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

#include <pluginlib/class_list_macros.hpp>

namespace isaac_sim_hardware
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace
{
const std::array<std::string, 5> kCommandNames = {"position", "velocity", "effort", "kp", "kd"};
constexpr double kGainsRefreshSeconds = 1.0;  // resend unchanged gains this often

std::mutex & bridge_mutex()
{
  static std::mutex mutex;
  return mutex;
}

std::weak_ptr<IsaacBridge> & bridge_instance()
{
  static std::weak_ptr<IsaacBridge> instance;
  return instance;
}
}  // namespace

// ── IsaacBridge ────────────────────────────────────────────────────────────

std::shared_ptr<IsaacBridge> IsaacBridge::acquire(const std::string & prefix, double publish_rate)
{
  std::lock_guard<std::mutex> lock(bridge_mutex());
  if (auto bridge = bridge_instance().lock()) {
    if (bridge->prefix() != prefix) {
      RCLCPP_WARN(
        rclcpp::get_logger("isaac_sim_hardware"),
        "bridge already runs with topic_prefix '%s'; ignoring '%s'", bridge->prefix().c_str(),
        prefix.c_str());
    }
    return bridge;
  }
  std::shared_ptr<IsaacBridge> bridge(new IsaacBridge(prefix, publish_rate));
  bridge_instance() = bridge;
  return bridge;
}

IsaacBridge::IsaacBridge(const std::string & prefix, double publish_rate)
: prefix_(prefix)
{
  node_ = std::make_shared<rclcpp::Node>("isaac_sim_bridge");
  command_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(prefix + "/joint_command", 10);
  gains_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(prefix + "/joint_gains", 10);
  state_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    prefix + "/joint_states", rclcpp::SensorDataQoS().keep_last(1),
    [this](const sensor_msgs::msg::JointState & msg) {on_state(msg);});
  last_state_time_ = last_gains_time_ = node_->now();
  timer_ = node_->create_wall_timer(
    std::chrono::duration<double>(1.0 / std::max(1.0, publish_rate)), [this] {publish();});
  executor_.add_node(node_);
  spin_thread_ = std::thread([this] {executor_.spin();});
  RCLCPP_INFO(
    node_->get_logger(), "publishing %s/joint_command at %.0f Hz and %s/joint_gains, reading "
    "%s/joint_states", prefix.c_str(), publish_rate, prefix.c_str(), prefix.c_str());
}

IsaacBridge::~IsaacBridge()
{
  executor_.cancel();
  if (spin_thread_.joinable()) {spin_thread_.join();}
}

std::size_t IsaacBridge::register_joint(const std::string & name)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = index_.find(name);
  if (it != index_.end()) {return it->second;}
  const std::size_t index = names_.size();
  names_.push_back(name);
  index_[name] = index;
  commands_.emplace_back();
  states_.emplace_back();
  return index;
}

void IsaacBridge::set_command(std::size_t index, const Command & command)
{
  std::lock_guard<std::mutex> lock(mutex_);
  commands_[index] = command;
}

IsaacBridge::State IsaacBridge::get_state(std::size_t index)
{
  std::lock_guard<std::mutex> lock(mutex_);
  return states_[index];
}

double IsaacBridge::seconds_since_state(const rclcpp::Time & now)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!have_state_ || now.get_clock_type() != last_state_time_.get_clock_type()) {return 1e9;}
  return (now - last_state_time_).seconds();
}

void IsaacBridge::publish()
{
  sensor_msgs::msg::JointState command, gains;
  bool changed;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (names_.empty()) {return;}
    command.name = names_;
    gains.name = names_;
    for (const auto & c : commands_) {
      command.position.push_back(c.position);
      command.velocity.push_back(c.velocity);
      command.effort.push_back(c.effort);
      gains.position.push_back(c.kp);
      gains.velocity.push_back(c.kd);
      gains.effort.push_back(c.effort_limit);
    }
    changed = gains.name != last_gains_.name || gains.position != last_gains_.position ||
      gains.velocity != last_gains_.velocity || gains.effort != last_gains_.effort;
  }
  const auto now = node_->now();
  command.header.stamp = now;
  command_pub_->publish(command);
  if (changed || (now - last_gains_time_).seconds() >= kGainsRefreshSeconds) {
    gains.header.stamp = now;
    gains_pub_->publish(gains);
    std::lock_guard<std::mutex> lock(mutex_);
    last_gains_ = gains;
    last_gains_time_ = now;
  }
}

void IsaacBridge::on_state(const sensor_msgs::msg::JointState & msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (std::size_t i = 0; i < msg.name.size(); ++i) {
    const auto it = index_.find(msg.name[i]);
    if (it == index_.end()) {continue;}
    State & s = states_[it->second];
    if (i < msg.position.size()) {s.position = msg.position[i];}
    if (i < msg.velocity.size()) {s.velocity = msg.velocity[i];}
    if (i < msg.effort.size()) {s.effort = msg.effort[i];}
    s.valid = true;
  }
  last_state_time_ = node_->now();
  have_state_ = true;
}

// ── IsaacSimSystem ─────────────────────────────────────────────────────────

CallbackReturn IsaacSimSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {return CallbackReturn::ERROR;}
  const auto logger = get_logger();
  try {
    const auto & hw = info_.hardware_parameters;
    const auto get = [&](const char * key, double & out) {
        if (hw.count(key)) {out = std::stod(hw.at(key));}
      };
    if (hw.count("topic_prefix")) {prefix_ = hw.at("topic_prefix");}
    get("publish_rate", publish_rate_);
    get("state_timeout", state_timeout_);
    get("velocity_kd", velocity_kd_);
    get("position_kp", position_kp_);
    get("position_kd", position_kd_);
    get("default_effort_limit", default_effort_limit_);

    for (const auto & joint : info_.joints) {
      Joint j;
      j.name = joint.name;
      bool has_kp = false, has_kd = false, has_position = false, has_velocity = false;
      for (const auto & ci : joint.command_interfaces) {
        if (std::find(kCommandNames.begin(), kCommandNames.end(), ci.name) == kCommandNames.end()) {
          RCLCPP_ERROR(
            logger, "joint '%s': unsupported command interface '%s'", joint.name.c_str(),
            ci.name.c_str());
          return CallbackReturn::ERROR;
        }
        has_kp |= ci.name == "kp";
        has_kd |= ci.name == "kd";
        has_position |= ci.name == "position";
        has_velocity |= ci.name == "velocity";
      }
      // Drive gains when no controller provides them: a velocity-only joint (wheel) tracks
      // its target through damping; a position-only joint through position_kp/kd.
      if (has_position && !has_kp) {j.kp = position_kp_;}
      if ((has_position && !has_kd) || (has_velocity && !has_position && !has_kd)) {
        j.kd = has_position ? position_kd_ : velocity_kd_;
      }
      const auto limit = info_.limits.find(joint.name);
      j.effort_limit = (limit != info_.limits.end() && limit->second.has_effort_limits) ?
        limit->second.max_effort : default_effort_limit_;
      const auto & p = joint.parameters;
      if (p.count("kp")) {j.kp = std::stod(p.at("kp"));}
      if (p.count("kd")) {j.kd = std::stod(p.at("kd"));}
      if (p.count("effort_limit")) {j.effort_limit = std::stod(p.at("effort_limit"));}
      joints_.push_back(std::move(j));
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger, "invalid parameter: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn IsaacSimSystem::on_configure(const rclcpp_lifecycle::State &)
{
  bridge_ = IsaacBridge::acquire(prefix_, publish_rate_);
  for (auto & j : joints_) {
    j.bridge_index = bridge_->register_joint(j.name);
    for (std::size_t c = 0; c < kNumCommands; ++c) {
      const std::string name = j.name + "/" + kCommandNames[c];
      j.commands[c] = has_command(name) ? get_command_interface_handle(name) : nullptr;
    }
    j.position_state = has_state(j.name + "/position") ? get_state_interface_handle(j.name + "/position") : nullptr;
    j.velocity_state = has_state(j.name + "/velocity") ? get_state_interface_handle(j.name + "/velocity") : nullptr;
    j.effort_state = has_state(j.name + "/effort") ? get_state_interface_handle(j.name + "/effort") : nullptr;
    j.other_states.clear();
    for (const auto & joint : info_.joints) {
      if (joint.name != j.name) {continue;}
      for (const auto & si : joint.state_interfaces) {
        if (si.name != "position" && si.name != "velocity" && si.name != "effort") {
          j.other_states.push_back(get_state_interface_handle(j.name + "/" + si.name));
        }
      }
    }
    RCLCPP_INFO(
      get_logger(), "%s: default kp %.2f, kd %.2f, torque limit %.1f N*m", j.name.c_str(), j.kp,
      j.kd, j.effort_limit);
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn IsaacSimSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  bridge_.reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn IsaacSimSystem::on_activate(const rclcpp_lifecycle::State &)
{
  // Start from a command no controller has written yet (NaN): write() then holds the
  // simulated joint where it is, with the default gains.
  for (auto & j : joints_) {
    j.last_command.fill(std::numeric_limits<double>::quiet_NaN());
    for (auto & handle : j.commands) {
      if (handle) {std::ignore = set_command(handle, std::numeric_limits<double>::quiet_NaN(), true);}
    }
  }
  active_ = true;
  timeout_logged_ = false;
  return CallbackReturn::SUCCESS;
}

CallbackReturn IsaacSimSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  write_free();  // like a disabled motor: no stiffness, no damping, no torque
  return CallbackReturn::SUCCESS;
}

return_type IsaacSimSystem::read(const rclcpp::Time & time, const rclcpp::Duration &)
{
  for (auto & j : joints_) {
    const auto s = bridge_->get_state(j.bridge_index);
    if (!s.valid) {continue;}
    if (j.position_state) {std::ignore = set_state(j.position_state, s.position, false);}
    if (j.velocity_state) {std::ignore = set_state(j.velocity_state, s.velocity, false);}
    if (j.effort_state) {std::ignore = set_state(j.effort_state, s.effort, false);}
    for (auto & other : j.other_states) {std::ignore = set_state(other, 0.0, false);}
  }
  if (active_ && state_timeout_ > 0.0) {
    const double age = bridge_->seconds_since_state(time);
    if (age > state_timeout_ && !timeout_logged_) {
      if (age > 1e8) {
        RCLCPP_WARN(
          get_logger(), "no joint states from the simulator yet on %s/joint_states (is Isaac Sim "
          "playing?)", prefix_.c_str());
      } else {
        RCLCPP_WARN(
          get_logger(), "no joint states from the simulator on %s/joint_states for %.1f s (is "
          "Isaac Sim playing?)", prefix_.c_str(), age);
      }
      timeout_logged_ = true;
    } else if (age <= state_timeout_) {
      timeout_logged_ = false;
    }
  }
  return return_type::OK;
}

return_type IsaacSimSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!active_) {return return_type::OK;}
  for (auto & j : joints_) {
    for (std::size_t c = 0; c < kNumCommands; ++c) {
      if (j.commands[c]) {std::ignore = get_command(j.commands[c], j.last_command[c], false);}
    }
    const auto s = bridge_->get_state(j.bridge_index);
    IsaacBridge::Command cmd;
    const auto value = [&](Cmd c, double fallback) {
        return (j.commands[c] && !std::isnan(j.last_command[c])) ? j.last_command[c] : fallback;
      };
    cmd.position = value(kPosition, s.position);
    cmd.velocity = value(kVelocity, 0.0);
    cmd.effort = value(kEffort, 0.0);
    cmd.kp = value(kKp, j.kp);
    cmd.kd = value(kKd, j.kd);
    cmd.effort_limit = j.effort_limit;
    bridge_->set_command(j.bridge_index, cmd);
  }
  return return_type::OK;
}

void IsaacSimSystem::write_free()
{
  if (!bridge_) {return;}
  for (auto & j : joints_) {
    IsaacBridge::Command cmd;
    cmd.position = bridge_->get_state(j.bridge_index).position;
    cmd.effort_limit = j.effort_limit;
    bridge_->set_command(j.bridge_index, cmd);
  }
}

}  // namespace isaac_sim_hardware

PLUGINLIB_EXPORT_CLASS(isaac_sim_hardware::IsaacSimSystem, hardware_interface::SystemInterface)
