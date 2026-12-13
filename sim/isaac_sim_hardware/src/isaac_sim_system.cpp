#include "isaac_sim_hardware/isaac_sim_system.hpp"

#include <algorithm>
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
constexpr std::size_t kMaxSteps = 64;    // steps kept that no control cycle read yet
constexpr int64_t kStampSlack = 1000;    // ns a step's stamp may be off by rounding
constexpr int64_t kSecond = 1000000000;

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

builtin_interfaces::msg::Time to_stamp(int64_t ns)
{
  builtin_interfaces::msg::Time t;
  t.sec = static_cast<int32_t>(ns / kSecond);
  t.nanosec = static_cast<uint32_t>(ns % kSecond);
  return t;
}
}  // namespace

// ── IsaacBridge ────────────────────────────────────────────────────────────

std::shared_ptr<IsaacBridge> IsaacBridge::acquire(const std::string & prefix)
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
  std::shared_ptr<IsaacBridge> bridge(new IsaacBridge(prefix));
  bridge_instance() = bridge;
  return bridge;
}

IsaacBridge::IsaacBridge(const std::string & prefix)
: prefix_(prefix)
{
  node_ = std::make_shared<rclcpp::Node>("isaac_sim_bridge");
  command_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(prefix + "/joint_command", 10);
  gains_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(prefix + "/joint_gains", 10);
  // Every step, none dropped: a control cycle reads the first step of its window.
  state_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    prefix + "/motor_states", rclcpp::QoS(kMaxSteps).reliable(),
    [this](const sensor_msgs::msg::JointState & msg) {on_state(msg);});
  // wait_for_commands: fixed from here on, so the callbacks can index sources_.
  const auto topics = node_->declare_parameter<std::vector<std::string>>(
    "wait_for_commands", std::vector<std::string>{});
  sources_.resize(topics.size());
  std::string listed;
  for (std::size_t i = 0; i < topics.size(); ++i) {
    sources_[i].topic = topics[i];
    sources_[i].subscription = node_->create_subscription<std_msgs::msg::UInt64>(
      topics[i], rclcpp::SystemDefaultsQoS(),
      [this, i](const std_msgs::msg::UInt64 &) {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          ++sources_[i].count;
          sources_[i].last = std::chrono::steady_clock::now();
        }
        arrived_.notify_all();
      });
    listed += (listed.empty() ? "" : ", ") + std::string(sources_[i].subscription->get_topic_name());
  }
  last_state_time_ = node_->now();
  executor_.add_node(node_);
  spin_thread_ = std::thread([this] {executor_.spin();});
  RCLCPP_INFO(
    node_->get_logger(), "reading %s/motor_states every physics step, publishing %s/joint_command "
    "and %s/joint_gains once per control cycle", prefix.c_str(), prefix.c_str(), prefix.c_str());
  if (!sources_.empty()) {
    RCLCPP_INFO(
      node_->get_logger(), "before the controllers run, every control cycle waits for a message on "
      "each of %s that had one in the last 0.5 s, at most until a control period after the cycle "
      "before", listed.c_str());
  }
}

IsaacBridge::~IsaacBridge()
{
  executor_.cancel();
  if (spin_thread_.joinable()) {spin_thread_.join();}
}

void IsaacBridge::configure(unsigned int rate, double step_wait)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const int64_t cycle_ns = kSecond / std::max(1u, rate);
  if (cycle_ns_ > 0) {
    if (cycle_ns != cycle_ns_) {
      RCLCPP_WARN(
        node_->get_logger(), "a component reads at %u Hz, the control cycles run at %.1f Hz",
        rate, 1e9 / static_cast<double>(cycle_ns_));
    }
    return;
  }
  cycle_ns_ = cycle_ns;
  step_wait_ = std::chrono::nanoseconds(static_cast<int64_t>(std::max(0.0, step_wait) * 1e9));
  RCLCPP_INFO(
    node_->get_logger(), "every control cycle reads one physics step: the first of each %.1f ms of "
    "simulation time, waiting up to %.2f s for it", static_cast<double>(cycle_ns_) * 1e-6, step_wait);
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
  latest_.emplace_back();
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

void IsaacBridge::set_active(bool active)
{
  std::lock_guard<std::mutex> lock(mutex_);
  active_ = std::max(0, active_ + (active ? 1 : -1));
}

int64_t IsaacBridge::window(int64_t ns) const
{
  return (ns + kStampSlack) / (cycle_ns_ > 0 ? cycle_ns_ : kSecond / 100);
}

bool IsaacBridge::take_step()
{
  if (steps_.empty()) {return false;}
  const int64_t newest = window(steps_.back().ns);
  if (newest <= window_) {    // the rest of the window read last
    steps_.clear();
    return false;
  }
  auto first = std::find_if(
    steps_.begin(), steps_.end(), [&](const Step & s) {return window(s.ns) == newest;});
  step_ns_ = first->ns;
  window_ = newest;
  for (std::size_t i = 0; i < first->states.size() && i < states_.size(); ++i) {
    states_[i] = first->states[i];
  }
  steps_.erase(steps_.begin(), std::next(first));
  return true;
}

int64_t IsaacBridge::sync(std::uint64_t & cycle)
{
  std::unique_lock<std::mutex> lock(mutex_);
  // A control cycle starts with the first read() after the components wrote. The counters alone
  // would let the first component to become active start every cycle: the ones read before it
  // would always get the step before.
  if (writes_ == 0 && cycle != cycle_) {      // a later component of the same control cycle
    cycle = cycle_;
    return step_ns_;
  }
  // A new control cycle: the cycle before's commands go out if some active component didn't
  // write them (it stopped, or failed), then the cycle waits for its step and, with a new one, for
  // the commands (wait_for_commands).
  const bool skipped = writes_ > 0 && !published_;
  writes_ = 0;
  published_ = false;
  if (skipped) {
    controllers_ran();
    lock.unlock();
    publish();
    lock.lock();
  }
  const auto deadline = std::chrono::steady_clock::now() + step_wait_;
  bool took = take_step();
  while (!took && arrived_.wait_until(lock, deadline) != std::cv_status::timeout) {
    took = take_step();
  }
  took = took || take_step();
  if (took && !sources_.empty()) {wait_for_commands(lock);}
  last_cycle_ = std::chrono::steady_clock::now();
  const bool stalled = !took && have_state_ && !stalled_;
  const bool resumed = took && stalled_;
  stalled_ = !took && have_state_;
  const int64_t ns = step_ns_;
  cycle = ++cycle_;
  lock.unlock();
  if (!sources_.empty()) {log_command_waits();}
  if (stalled) {
    RCLCPP_WARN(
      node_->get_logger(), "no physics step for %.2f s (is Isaac Sim paused or stopped?): the "
      "control cycles run every %.2f s on the step at %.3f s", step_wait_.count() * 1e-9,
      step_wait_.count() * 1e-9, ns * 1e-9);
  } else if (resumed) {
    RCLCPP_INFO(node_->get_logger(), "physics steps again: the control cycles follow them");
  }
  return ns;
}

void IsaacBridge::controllers_ran()
{
  for (auto & s : sources_) {s.count_at_run = s.count;}
}

bool IsaacBridge::commands_pending(std::chrono::steady_clock::time_point start) const
{
  constexpr auto kSending = std::chrono::milliseconds(500);   // a source sends while it did lately
  for (const auto & s : sources_) {
    if (s.count > 0 && start - s.last < kSending && s.count == s.count_at_run) {return true;}
  }
  return false;
}

void IsaacBridge::wait_for_commands(std::unique_lock<std::mutex> & lock)
{
  // On the robot the next cycle comes a control period after the one before, and a program has
  // had until then to answer its states; here this cycle's states aren't out yet either.
  const auto start = std::chrono::steady_clock::now();
  const auto deadline = last_cycle_ + std::chrono::nanoseconds(cycle_ns_);
  ++waits_.cycles;
  if (start >= deadline || !commands_pending(start)) {return;}
  bool pending = true;
  while (pending && arrived_.wait_until(lock, deadline) != std::cv_status::timeout) {
    pending = commands_pending(start);
  }
  pending = pending && commands_pending(start);
  const auto waited = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now() - start);
  ++waits_.waited;
  waits_.timed_out += pending ? 1 : 0;
  waits_.total += waited;
  waits_.longest = std::max(waits_.longest, waited);
}

void IsaacBridge::log_command_waits()
{
  decltype(waits_) w;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = std::chrono::steady_clock::now();
    if (waits_.since == std::chrono::steady_clock::time_point{}) {waits_.since = now;}
    if (now - waits_.since < std::chrono::seconds(20)) {return;}
    w = waits_;
    waits_ = {};
    waits_.since = now;
  }
  if (w.waited == 0) {return;}
  RCLCPP_INFO(
    node_->get_logger(), "commands: %llu of %llu control cycles waited for them, %.2f ms on average, "
    "%.2f ms at most; %llu until a control period after the cycle before",
    static_cast<unsigned long long>(w.waited), static_cast<unsigned long long>(w.cycles),
    static_cast<double>(w.total.count()) * 1e-6 / static_cast<double>(w.waited),
    static_cast<double>(w.longest.count()) * 1e-6, static_cast<unsigned long long>(w.timed_out));
}

void IsaacBridge::wrote()
{
  bool last, announce = false;
  int active;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    last = ++writes_ >= active_ && !published_;
    published_ = published_ || last;
    if (last) {controllers_ran();}
    announce = last && !announced_;
    announced_ = announced_ || last;
    active = active_;
  }
  if (last) {publish();}
  if (announce) {
    RCLCPP_INFO(
      node_->get_logger(), "%d components write every control cycle: %s/joint_command goes out "
      "after the last one", active, prefix_.c_str());
  }
}

void IsaacBridge::publish()
{
  sensor_msgs::msg::JointState command, gains;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (names_.empty() || step_ns_ < 0) {return;}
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
    command.header.stamp = gains.header.stamp = to_stamp(step_ns_);
  }
  command_pub_->publish(command);
  gains_pub_->publish(gains);
}

void IsaacBridge::on_state(const sensor_msgs::msg::JointState & msg)
{
  const int64_t ns = static_cast<int64_t>(msg.header.stamp.sec) * kSecond + msg.header.stamp.nanosec;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (ns < last_ns_) {      // Stop and Play: the simulation time starts over
      steps_.clear();
      step_ns_ = window_ = -1;
    }
    last_ns_ = ns;
    for (std::size_t i = 0; i < msg.name.size(); ++i) {
      const auto it = index_.find(msg.name[i]);
      if (it == index_.end()) {continue;}
      State & s = latest_[it->second];
      if (i < msg.position.size()) {s.position = msg.position[i];}
      if (i < msg.velocity.size()) {s.velocity = msg.velocity[i];}
      if (i < msg.effort.size()) {s.effort = msg.effort[i];}
      s.valid = true;
    }
    steps_.push_back(Step{ns, latest_});
    if (steps_.size() > kMaxSteps) {steps_.pop_front();}
    last_state_time_ = node_->now();
    have_state_ = true;
  }
  arrived_.notify_all();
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
    get("state_timeout", state_timeout_);
    get("step_wait", step_wait_);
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
      // Gains when no controller provides them: a velocity-only joint (wheel) tracks its target
      // through damping; a position-only joint through position_kp/kd.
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
  bridge_ = IsaacBridge::acquire(prefix_);
  bridge_->configure(info_.rw_rate, step_wait_);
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
  bridge_->set_active(true);
  timeout_logged_ = false;
  return CallbackReturn::SUCCESS;
}

CallbackReturn IsaacSimSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  bridge_->set_active(false);
  write_free();  // like a disabled motor: no stiffness, no damping, no torque
  bridge_->publish();
  return CallbackReturn::SUCCESS;
}

return_type IsaacSimSystem::read(const rclcpp::Time & time, const rclcpp::Duration &)
{
  bridge_->sync(cycle_);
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
          get_logger(), "no motor states yet on %s/motor_states (is Isaac Sim playing, with "
          "motor_model_node running?)", prefix_.c_str());
      } else {
        RCLCPP_WARN(
          get_logger(), "no motor states on %s/motor_states for %.1f s (is Isaac Sim playing, with "
          "motor_model_node running?)", prefix_.c_str(), age);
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
  bridge_->wrote();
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
