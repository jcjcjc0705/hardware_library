#include "wheeltec_gripper_hardware/wheeltec_gripper_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <set>
#include <thread>

#include <pluginlib/class_list_macros.hpp>

#include "hw_transport/registry.hpp"

namespace wheeltec_gripper_hardware
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace
{
// Command frame on the gripper's address, 8 bytes:
//   mode | direction | subdivision | data_H data_L | speed_H speed_L (rad/s x10) | 0
// mode 0 = status query (all zero), 2 = relative move (data = deg x10). Modes 1, 3, 4 are left
// alone: 1 makes the motor creep on CAN, 3 (speed) and its stop reset the firmware's target, 4
// ignores the stroke limits. Status reply on 0x0A: address | reached | speed 2B | angle 4B (deg x10).
constexpr std::uint32_t kFeedbackId = 0x0A;
constexpr std::uint8_t kModeRelative = 2;
constexpr std::uint8_t kClose = 1, kOpen = 0;
constexpr std::uint8_t kSubdivision = 32;
constexpr std::int32_t kFullStroke = 18000;      // 0.1 deg: past either end, the firmware stops there
constexpr double kStaleReached = 0.5;            // s after a move during which "reached" may be old
constexpr std::int32_t kResyncTolerance = 20;    // 0.1 deg

const std::array<std::string, 4> kStateNames = {"position", "velocity", "reached", "synced"};

constexpr double kDegPerRad = 180.0 / M_PI;

hw_transport::CanFrame query_frame(std::uint8_t address)
{
  hw_transport::CanFrame frame;
  frame.id = address;
  frame.len = 8;   // all zero: mode 0
  return frame;
}
}  // namespace

WheeltecGripperSystem::~WheeltecGripperSystem()
{
  release_bus();
}

CallbackReturn WheeltecGripperSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {return CallbackReturn::ERROR;}
  const auto logger = get_logger();

  try {
    const auto & hw = info_.hardware_parameters;
    if (!hw.count("transport") || !hw.count("port")) {
      RCLCPP_ERROR(logger, "<hardware> needs the 'transport' and 'port' params");
      return CallbackReturn::ERROR;
    }
    transport_ = hw.at("transport");
    port_ = hw.at("port");
    for (const auto & [key, value] : hw) {
      if (key.rfind("transport.", 0) == 0) {transport_params_[key.substr(10)] = value;}
    }
    if (hw.count("speed")) {speed_ = std::stod(hw.at("speed"));}
    if (hw.count("feedback_timeout")) {feedback_timeout_ = std::stod(hw.at("feedback_timeout"));}
    if (hw.count("max_frame_rate")) {max_frame_rate_ = std::stod(hw.at("max_frame_rate"));}
    if (!(speed_ >= 0.1 && speed_ <= 42.0)) {
      RCLCPP_ERROR(logger, "speed must be within 0.1-42 rad/s");
      return CallbackReturn::ERROR;
    }
    if (!(max_frame_rate_ > 0.0) || !(feedback_timeout_ > 0.0)) {
      RCLCPP_ERROR(logger, "max_frame_rate and feedback_timeout must be > 0");
      return CallbackReturn::ERROR;
    }

    std::set<unsigned long> addresses;
    for (const auto & joint : info_.joints) {
      auto g = std::make_unique<Gripper>();
      g->joint = joint.name;
      const auto & p = joint.parameters;
      if (!p.count("can_id")) {
        RCLCPP_ERROR(logger, "joint '%s' needs the 'can_id' param (the gripper's address)", joint.name.c_str());
        return CallbackReturn::ERROR;
      }
      const auto address = std::stoul(p.at("can_id"), nullptr, 0);
      if (address < 1 || address > 18 || !addresses.insert(address).second) {
        RCLCPP_ERROR(logger, "joint '%s': can_id must be a unique address in 1-18", joint.name.c_str());
        return CallbackReturn::ERROR;
      }
      g->address = static_cast<std::uint8_t>(address);
      if (p.count("open_position")) {
        g->open = static_cast<std::int32_t>(std::lround(std::stod(p.at("open_position")) * kDegPerRad * 10.0));
      }
      if (p.count("closed_position")) {
        g->closed = static_cast<std::int32_t>(std::lround(std::stod(p.at("closed_position")) * kDegPerRad * 10.0));
      }
      if (g->open < 0 || g->closed <= g->open || g->closed > 65535) {
        RCLCPP_ERROR(logger, "joint '%s': need 0 <= open_position < closed_position <= 1143 rad", joint.name.c_str());
        return CallbackReturn::ERROR;
      }
      for (const auto & ci : joint.command_interfaces) {
        if (ci.name != "position") {
          RCLCPP_ERROR(
            logger, "joint '%s': only the position command interface is supported, not '%s'",
            joint.name.c_str(), ci.name.c_str());
          return CallbackReturn::ERROR;
        }
      }
      for (const auto & si : joint.state_interfaces) {
        if (std::find(kStateNames.begin(), kStateNames.end(), si.name) == kStateNames.end()) {
          RCLCPP_ERROR(logger, "joint '%s': unsupported state interface '%s'", joint.name.c_str(), si.name.c_str());
          return CallbackReturn::ERROR;
        }
      }
      grippers_.push_back(std::move(g));
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger, "invalid parameter: %s", e.what());
    return CallbackReturn::ERROR;
  }

  tx_frames_.reserve(grippers_.size());
  return CallbackReturn::SUCCESS;
}

CallbackReturn WheeltecGripperSystem::on_configure(const rclcpp_lifecycle::State &)
{
  const auto logger = get_logger();
  if (!bus_) {
    try {
      bus_ = hw_transport::acquire_can_bus(transport_, port_, transport_params_);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(logger, "%s", e.what());
      return CallbackReturn::ERROR;
    }
    subscription_ = bus_->subscribe(
      kFeedbackId, false, [this](const hw_transport::CanFrame & f) {on_feedback(f);});
  }

  for (auto & g : grippers_) {
    const char * joint = g->joint.c_str();
    std::uint64_t before;
    {
      std::lock_guard<std::mutex> lock(replies_mutex_);
      before = g->replies.count;
    }
    bool answered = false;
    Replies r;
    // It answers in a few ms. Short tries: controller_manager's loop waits while a component
    // configures, so a gripper that doesn't answer must not stall the other devices for long (a DM
    // limb times out after 1 s): 3 x 36 ms at most.
    for (int attempt = 0; attempt < 3 && !answered; ++attempt) {
      bus_->send(query_frame(g->address));
      for (int i = 0; i < 18 && !answered; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        std::lock_guard<std::mutex> lock(replies_mutex_);
        answered = g->replies.count != before;
        r = g->replies;
      }
    }
    if (!answered) {
      RCLCPP_ERROR(
        logger, "%s: no status reply from address %u on 0x0A (check power, CAN wiring and "
        "termination, the address)", joint, g->address);
      release_bus();
      return CallbackReturn::ERROR;
    }
    g->synced = false;
    g->moved = false;
    const std::string cmd_name = g->joint + "/position";
    g->position_command = has_command(cmd_name) ? get_command_interface_handle(cmd_name) : nullptr;
    for (std::size_t s = 0; s < kNumStates; ++s) {
      const std::string name = g->joint + "/" + kStateNames[s];
      g->states[s] = has_state(name) ? get_state_interface_handle(name) : nullptr;
    }
    RCLCPP_INFO(
      logger, "%s: address %u at %.1f deg, stroke %.1f-%.1f deg, %.1f rad/s; its target is unknown "
      "until the first command (a full stroke)", joint, g->address, r.angle_deg, g->open / 10.0,
      g->closed / 10.0, speed_);
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn WheeltecGripperSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  release_bus();
  return CallbackReturn::SUCCESS;
}

CallbackReturn WheeltecGripperSystem::on_activate(const rclcpp_lifecycle::State &)
{
  for (auto & g : grippers_) {
    g->frames_started = false;
    g->slot = 0;
    if (g->position_command) {
      std::ignore = set_command(g->position_command, std::numeric_limits<double>::quiet_NaN(), true);
    }
  }
  first_cycle_ = true;
  consecutive_send_failures_ = 0;
  active_ = true;
  return CallbackReturn::SUCCESS;
}

CallbackReturn WheeltecGripperSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  // Nothing to send: a move under way finishes at its target and the motor keeps its holding
  // current. A stop would reset the firmware's target.
  active_ = false;
  return CallbackReturn::SUCCESS;
}

CallbackReturn WheeltecGripperSystem::on_shutdown(const rclcpp_lifecycle::State &)
{
  active_ = false;
  release_bus();
  return CallbackReturn::SUCCESS;
}

CallbackReturn WheeltecGripperSystem::on_error(const rclcpp_lifecycle::State &)
{
  active_ = false;
  release_bus();
  return CallbackReturn::SUCCESS;
}

return_type WheeltecGripperSystem::read(const rclcpp::Time & time, const rclcpp::Duration &)
{
  for (auto & g : grippers_) {
    Replies r;
    {
      std::lock_guard<std::mutex> lock(replies_mutex_);
      r = g->replies;
    }
    if (active_) {
      if (first_cycle_ || r.count != g->seen_count) {
        g->seen_count = r.count;
        g->last_reply_time = time;
      } else if ((time - g->last_reply_time).seconds() > feedback_timeout_) {
        RCLCPP_ERROR(
          get_logger(), "%s: no status reply from address %u for %.0f ms", g->joint.c_str(),
          g->address, (time - g->last_reply_time).seconds() * 1e3);
        return return_type::ERROR;
      }
      // A move that finished far from the tracked target: a command frame was lost.
      const auto angle = static_cast<std::int32_t>(std::lround(r.angle_deg * 10.0));
      if (g->synced && r.reached && (!g->moved || (time - g->last_move).seconds() > kStaleReached) &&
        std::abs(angle - g->tracked) > kResyncTolerance)
      {
        RCLCPP_WARN(
          get_logger(), "%s: reached %.1f deg, but the target should be %.1f deg (lost frame?); "
          "following the position", g->joint.c_str(), angle / 10.0, g->tracked / 10.0);
        g->tracked = std::clamp(angle, g->open, g->closed);
      }
    }
    const double values[kNumStates] = {
      r.angle_deg / kDegPerRad, r.velocity_deg_s / kDegPerRad, r.reached ? 1.0 : 0.0,
      g->synced ? 1.0 : 0.0};
    for (std::size_t s = 0; s < kNumStates; ++s) {
      if (g->states[s]) {std::ignore = set_state(g->states[s], values[s], false);}
    }
  }
  first_cycle_ = false;
  return return_type::OK;
}

return_type WheeltecGripperSystem::write(const rclcpp::Time & time, const rclcpp::Duration &)
{
  if (!active_) {return return_type::OK;}
  tx_frames_.clear();

  // At most one frame per gripper per cycle and max_frame_rate per second, every other one a
  // status query, so the status keeps coming while the command changes.
  const double min_interval = 0.9 / max_frame_rate_;  // 0.9: tolerate cycle jitter
  for (auto & g : grippers_) {
    if (g->frames_started && (time - g->last_frame).seconds() < min_interval) {continue;}
    g->last_frame = time;
    g->frames_started = true;

    double command = std::numeric_limits<double>::quiet_NaN();
    if (g->position_command) {std::ignore = get_command(g->position_command, command, false);}
    const bool command_slot = g->slot++ % 2 == 0;
    if (!command_slot || !std::isfinite(command)) {
      tx_frames_.push_back(query_frame(g->address));
      continue;
    }
    const std::int32_t desired = std::clamp(
      static_cast<std::int32_t>(std::lround(command * kDegPerRad * 10.0)), g->open, g->closed);
    if (!g->synced) {
      // Unknown target: a full stroke sets it. For a position in between, a full open sets it and
      // the move follows on the next command frame (~40 ms later); the firmware starts moving
      // about 100 ms after a frame, so the gripper heads for the position without opening first.
      const bool close = desired >= g->closed;
      if (!close && desired > g->open) {
        RCLCPP_INFO(
          get_logger(), "%s: the firmware's target is unknown: a full open sets it, then the move to %.1f deg",
          g->joint.c_str(), desired / 10.0);
      }
      tx_frames_.push_back(move_frame(*g, close, kFullStroke));
      g->tracked = close ? g->closed : g->open;
      g->synced = true;
    } else if (desired != g->tracked) {
      const std::int32_t delta = desired - g->tracked;
      tx_frames_.push_back(move_frame(*g, delta > 0, std::abs(delta)));
      g->tracked = desired;
    } else {
      tx_frames_.push_back(query_frame(g->address));
      continue;
    }
    g->last_move = time;
    g->moved = true;
  }

  if (tx_frames_.empty()) {return return_type::OK;}
  if (!bus_->send(tx_frames_)) {
    if (++consecutive_send_failures_ >= 10) {
      RCLCPP_ERROR(get_logger(), "the CAN adapter refused 10 cycles in a row");
      return return_type::ERROR;
    }
  } else {
    consecutive_send_failures_ = 0;
  }
  return return_type::OK;
}

WheeltecGripperSystem::Gripper * WheeltecGripperSystem::by_address(std::uint8_t address)
{
  for (auto & g : grippers_) {
    if (g->address == address) {return g.get();}
  }
  return nullptr;
}

void WheeltecGripperSystem::on_feedback(const hw_transport::CanFrame & f)
{
  if (f.len < 8) {return;}
  Gripper * g = by_address(f.data[0]);
  if (!g) {return;}
  const std::int32_t raw = static_cast<std::int32_t>(
    (std::uint32_t{f.data[4]} << 24) | (std::uint32_t{f.data[5]} << 16) |
    (std::uint32_t{f.data[6]} << 8) | f.data[7]);
  const double angle = raw / 10.0;
  const auto now = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lock(replies_mutex_);
  Replies & r = g->replies;
  if (r.count > 0) {
    const double dt = std::chrono::duration<double>(now - r.stamp).count();
    if (dt > 0.005) {r.velocity_deg_s = (angle - r.angle_deg) / dt;}
  }
  r.angle_deg = angle;
  r.reached = f.data[1] != 0;
  r.stamp = now;
  ++r.count;
}

hw_transport::CanFrame WheeltecGripperSystem::move_frame(
  const Gripper & g, bool close, std::int32_t tenths) const
{
  const auto data = static_cast<std::uint16_t>(std::clamp<std::int32_t>(tenths, 0, 65535));
  const auto speed = static_cast<std::uint16_t>(std::lround(speed_ * 10.0));
  hw_transport::CanFrame frame;
  frame.id = g.address;
  frame.len = 8;
  frame.data = {kModeRelative, close ? kClose : kOpen, kSubdivision,
    static_cast<std::uint8_t>(data >> 8), static_cast<std::uint8_t>(data & 0xFF),
    static_cast<std::uint8_t>(speed >> 8), static_cast<std::uint8_t>(speed & 0xFF), 0};
  return frame;
}

void WheeltecGripperSystem::release_bus()
{
  if (bus_) {
    bus_->unsubscribe(subscription_);
    bus_.reset();
  }
}

}  // namespace wheeltec_gripper_hardware

PLUGINLIB_EXPORT_CLASS(
  wheeltec_gripper_hardware::WheeltecGripperSystem, hardware_interface::SystemInterface)
