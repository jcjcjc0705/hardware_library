#include "damiao_hardware/damiao_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <set>
#include <thread>

#include <pluginlib/class_list_macros.hpp>

#include "hw_transport/registry.hpp"

namespace damiao_hardware
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace
{
constexpr std::uint32_t kRegisterChannel = 0x7FF;
constexpr std::uint8_t kRegMasterId = 0x07;
constexpr std::uint8_t kRegTimeout = 0x09;
constexpr std::uint8_t kRegControlMode = 0x0A;
constexpr std::uint8_t kRegPmax = 0x15;
constexpr std::uint8_t kRegVmax = 0x16;
constexpr std::uint8_t kRegTmax = 0x17;
constexpr std::uint8_t kRegCurrentBandwidth = 0x18;  // I_BW, float
constexpr std::uint8_t kRegInternalPosition = 0x50;  // p_m
constexpr std::uint32_t kModeMit = 1;
constexpr double kKpMax = 500.0;  // fixed MIT gain ranges of the protocol
constexpr double kKdMax = 5.0;

const std::array<std::string, 5> kCommandNames = {"position", "velocity", "effort", "kp", "kd"};
const std::array<std::string, 6> kStateNames = {
  "position", "velocity", "effort", "temperature", "temperature_driver", "error"};

const char * error_text(int code)
{
  switch (code) {
    case 0x0: return "disabled";
    case 0x1: return "enabled";
    case 0x2: return "motor-side encoder not recognized";
    case 0x3: return "output-shaft encoder not recognized";
    case 0x5:
    case 0x7: return "encoder read error";
    case 0x8: return "overvoltage";
    case 0x9: return "undervoltage";
    case 0xA: return "overcurrent";
    case 0xB: return "MOS over-temperature";
    case 0xC: return "coil over-temperature";
    case 0xD: return "communication loss";
    case 0xE: return "overload";
    default: return "unknown fault";
  }
}

std::uint32_t float_to_uint(double x, double lo, double hi, int bits)
{
  const double span = hi - lo;
  if (!(span > 0.0)) {return 0;}
  x = std::clamp(x, lo, hi);
  return static_cast<std::uint32_t>((x - lo) * static_cast<double>((1u << bits) - 1) / span);
}

double uint_to_float(std::uint32_t x, double lo, double hi, int bits)
{
  return static_cast<double>(x) * (hi - lo) / static_cast<double>((1u << bits) - 1) + lo;
}

float as_float(std::uint32_t raw)
{
  float f;
  std::memcpy(&f, &raw, sizeof(f));
  return f;
}

std::uint32_t parse_id(const std::string & text)
{
  std::size_t used = 0;
  const unsigned long value = std::stoul(text, &used, 0);  // accepts 5, 0x12
  if (used != text.size()) {throw std::invalid_argument("not an integer: '" + text + "'");}
  return static_cast<std::uint32_t>(value);
}
}  // namespace

DamiaoSystem::~DamiaoSystem()
{
  if (bus_) {
    if (active_) {disable_all();}
    release_bus();
  }
}

CallbackReturn DamiaoSystem::on_init(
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
    if (hw.count("feedback_timeout")) {feedback_timeout_ = std::stod(hw.at("feedback_timeout"));}
    if (hw.count("current_loop_bandwidth")) {
      current_loop_bandwidth_ = std::stod(hw.at("current_loop_bandwidth"));
      if (!(current_loop_bandwidth_ >= 100.0 && current_loop_bandwidth_ <= 10000.0)) {
        RCLCPP_ERROR(logger, "current_loop_bandwidth must be in 100..10000 (the register's range)");
        return CallbackReturn::ERROR;
      }
    }

    std::set<std::uint32_t> can_ids, master_ids;
    for (const auto & joint : info_.joints) {
      Motor motor;
      motor.joint = joint.name;
      if (!joint.parameters.count("can_id") || !joint.parameters.count("master_id")) {
        RCLCPP_ERROR(logger, "joint '%s' needs the 'can_id' and 'master_id' params", joint.name.c_str());
        return CallbackReturn::ERROR;
      }
      const auto can_id = parse_id(joint.parameters.at("can_id"));
      const auto master_id = parse_id(joint.parameters.at("master_id"));
      if (can_id < 1 || can_id > 0x7FE || master_id < 1 || master_id > 0x7FE || can_id == master_id) {
        RCLCPP_ERROR(
          logger, "joint '%s': can_id 0x%X / master_id 0x%X must be distinct, in 1..0x7FE "
          "(Master ID 0 is not allowed)", joint.name.c_str(), can_id, master_id);
        return CallbackReturn::ERROR;
      }
      if (!can_ids.insert(can_id).second || !master_ids.insert(master_id).second) {
        RCLCPP_ERROR(logger, "joint '%s': can_id or master_id used twice", joint.name.c_str());
        return CallbackReturn::ERROR;
      }
      motor.can_id = static_cast<std::uint16_t>(can_id);
      motor.master_id = static_cast<std::uint16_t>(master_id);

      for (const auto & ci : joint.command_interfaces) {
        if (std::find(kCommandNames.begin(), kCommandNames.end(), ci.name) == kCommandNames.end()) {
          RCLCPP_ERROR(logger, "joint '%s': unsupported command interface '%s'", joint.name.c_str(), ci.name.c_str());
          return CallbackReturn::ERROR;
        }
      }
      for (const auto & si : joint.state_interfaces) {
        if (std::find(kStateNames.begin(), kStateNames.end(), si.name) == kStateNames.end()) {
          RCLCPP_ERROR(logger, "joint '%s': unsupported state interface '%s'", joint.name.c_str(), si.name.c_str());
          return CallbackReturn::ERROR;
        }
      }
      by_master_id_[master_id] = motors_.size();
      motors_.push_back(std::move(motor));
    }

    for (const auto & transmission : info_.transmissions) {
      for (const auto & tj : transmission.joints) {
        auto it = std::find_if(
          motors_.begin(), motors_.end(), [&](const Motor & m) {return m.joint == tj.name;});
        if (it == motors_.end()) {continue;}
        if (transmission.type != "transmission_interface/SimpleTransmission") {
          RCLCPP_ERROR(
            logger, "joint '%s': only SimpleTransmission is supported, not '%s'",
            tj.name.c_str(), transmission.type.c_str());
          return CallbackReturn::ERROR;
        }
        if (tj.mechanical_reduction == 0.0) {
          RCLCPP_ERROR(logger, "joint '%s': mechanical_reduction is 0", tj.name.c_str());
          return CallbackReturn::ERROR;
        }
        it->reduction = tj.mechanical_reduction;
        it->offset = tj.offset;
      }
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger, "invalid parameter: %s", e.what());
    return CallbackReturn::ERROR;
  }

  tx_frames_.reserve(motors_.size());
  return CallbackReturn::SUCCESS;
}

CallbackReturn DamiaoSystem::on_configure(const rclcpp_lifecycle::State &)
{
  const auto logger = get_logger();
  if (!bus_) {
    try {
      bus_ = hw_transport::acquire_can_bus(transport_, port_, transport_params_);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(logger, "%s", e.what());
      return CallbackReturn::ERROR;
    }
    subscription_ = bus_->subscribe_all([this](const hw_transport::CanFrame & f) {on_frame(f);});
  }

  for (auto & motor : motors_) {
    const char * joint = motor.joint.c_str();
    const auto master = read_register(motor, kRegMasterId);
    if (!master) {
      RCLCPP_ERROR(
        logger, "%s: no reply from CAN ID 0x%X (check power, CAN wiring and termination, can_id)",
        joint, motor.can_id);
      release_bus();
      return CallbackReturn::ERROR;
    }
    if (master->frame_id != motor.master_id) {
      RCLCPP_ERROR(
        logger, "%s: CAN ID 0x%X replies with Master ID 0x%X, but the URDF says 0x%X "
        "(wrong motor on this joint, or the URDF needs updating)",
        joint, motor.can_id, master->frame_id, motor.master_id);
      release_bus();
      return CallbackReturn::ERROR;
    }
    const auto mode = read_register(motor, kRegControlMode);
    if (!mode || mode->raw != kModeMit) {
      RCLCPP_ERROR(
        logger, "%s: control mode is %s, not MIT (1); set it with DMTool or dm_motor.py", joint,
        mode ? std::to_string(mode->raw).c_str() : "unreadable");
      release_bus();
      return CallbackReturn::ERROR;
    }
    const auto pmax = read_register(motor, kRegPmax);
    const auto vmax = read_register(motor, kRegVmax);
    const auto tmax = read_register(motor, kRegTmax);
    if (!pmax || !vmax || !tmax || !(as_float(pmax->raw) > 0.f) || !(as_float(vmax->raw) > 0.f) ||
      !(as_float(tmax->raw) > 0.f))
    {
      RCLCPP_ERROR(logger, "%s: couldn't read PMAX/VMAX/TMAX, which scale every MIT value", joint);
      release_bus();
      return CallbackReturn::ERROR;
    }
    {
      std::lock_guard<std::mutex> lock(feedback_mutex_);
      motor.pmax = as_float(pmax->raw);
      motor.vmax = as_float(vmax->raw);
      motor.tmax = as_float(tmax->raw);
    }
    const auto timeout = read_register(motor, kRegTimeout);
    if (timeout && timeout->raw == 0) {
      RCLCPP_WARN(
        logger, "%s: communication-loss protection is off (TIMEOUT = 0): if this program stops, "
        "the motor keeps executing its last command. Set TIMEOUT and save it with DMTool.", joint);
    }
    if (!check_current_loop(motor)) {
      release_bus();
      return CallbackReturn::ERROR;
    }
    const std::string bandwidth = current_loop_bandwidth_ > 0.0 ?
      ", I_BW " + std::to_string(static_cast<int>(std::lround(motor.current_loop_bandwidth))) : "";
    RCLCPP_INFO(
      logger, "%s: CAN ID 0x%X, Master ID 0x%X, MIT, PMAX/VMAX/TMAX %.1f/%.1f/%.1f, reduction %.3f%s",
      joint, motor.can_id, motor.master_id, motor.pmax, motor.vmax, motor.tmax, motor.reduction,
      bandwidth.c_str());

    // Handles of the interfaces the URDF declares; the rest stay null.
    for (std::size_t c = 0; c < kNumCommands; ++c) {
      const std::string name = motor.joint + "/" + kCommandNames[c];
      motor.commands[c] = has_command(name) ? get_command_interface_handle(name) : nullptr;
    }
    for (std::size_t s = 0; s < kNumStates; ++s) {
      const std::string name = motor.joint + "/" + kStateNames[s];
      motor.states[s] = has_state(name) ? get_state_interface_handle(name) : nullptr;
    }
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn DamiaoSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  release_bus();
  return CallbackReturn::SUCCESS;
}

CallbackReturn DamiaoSystem::on_activate(const rclcpp_lifecycle::State &)
{
  const auto logger = get_logger();
  for (auto & motor : motors_) {
    Feedback fb;
    if (!request_feedback(motor, fb)) {
      RCLCPP_ERROR(logger, "%s: no feedback from CAN ID 0x%X", motor.joint.c_str(), motor.can_id);
      return CallbackReturn::ERROR;
    }
    if (fb.error >= 2) {
      RCLCPP_ERROR(
        logger, "%s: motor reports a fault: %s (0x%X); clear it (DMTool, dm_motor.py "
        "clear_faults) once the cause is gone", motor.joint.c_str(), error_text(fb.error), fb.error);
      return CallbackReturn::ERROR;
    }
    if (!check_position(motor)) {return CallbackReturn::ERROR;}
  }

  // Never execute a command left over from a previous activation: start passive.
  for (auto & motor : motors_) {
    motor.last_command.fill(std::numeric_limits<double>::quiet_NaN());
    for (auto & handle : motor.commands) {
      if (handle) {std::ignore = set_command(handle, std::numeric_limits<double>::quiet_NaN(), true);}
    }
  }

  for (const auto & motor : motors_) {send_special(motor, 0xFC);}  // enable
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  for (auto & motor : motors_) {
    Feedback fb;
    if (!request_feedback(motor, fb) || fb.error != 1) {
      RCLCPP_ERROR(
        logger, "%s: didn't enable (state: %s)", motor.joint.c_str(),
        fb.count ? error_text(fb.error) : "no feedback");
      disable_all();
      return CallbackReturn::ERROR;
    }
    motor.kp_blocked_logged = false;
  }

  first_cycle_ = true;
  consecutive_send_failures_ = 0;
  active_ = true;
  RCLCPP_INFO(logger, "%zu motors enabled", motors_.size());
  return CallbackReturn::SUCCESS;
}

CallbackReturn DamiaoSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  disable_all();
  return CallbackReturn::SUCCESS;
}

CallbackReturn DamiaoSystem::on_shutdown(const rclcpp_lifecycle::State &)
{
  if (bus_) {
    if (active_) {disable_all();}
    active_ = false;
    release_bus();
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn DamiaoSystem::on_error(const rclcpp_lifecycle::State &)
{
  if (bus_) {
    disable_all();
    release_bus();
  }
  active_ = false;
  return CallbackReturn::SUCCESS;
}

return_type DamiaoSystem::read(const rclcpp::Time & time, const rclcpp::Duration &)
{
  for (auto & motor : motors_) {
    Feedback fb;
    {
      std::lock_guard<std::mutex> lock(feedback_mutex_);
      fb = motor.feedback;
    }
    if (active_) {
      if (first_cycle_ || fb.count != motor.seen_count) {
        motor.seen_count = fb.count;
        motor.last_feedback_time = time;
      } else if ((time - motor.last_feedback_time).seconds() > feedback_timeout_) {
        RCLCPP_ERROR(
          get_logger(), "%s: no feedback for %.0f ms", motor.joint.c_str(),
          (time - motor.last_feedback_time).seconds() * 1e3);
        return return_type::ERROR;
      }
      if (fb.error != 1) {
        RCLCPP_ERROR(
          get_logger(), "%s: motor is no longer enabled: %s (0x%X)", motor.joint.c_str(),
          error_text(fb.error), fb.error);
        return return_type::ERROR;
      }
    }
    if (fb.count == 0) {continue;}

    const double r = motor.reduction;
    const double values[kNumStates] = {
      (fb.raw_position + fb.turn_offset) / r + motor.offset,
      fb.velocity / r,
      fb.effort * r,
      static_cast<double>(fb.t_rotor),
      static_cast<double>(fb.t_mos),
      fb.error <= 1 ? 0.0 : static_cast<double>(fb.error)};
    for (std::size_t s = 0; s < kNumStates; ++s) {
      if (motor.states[s]) {std::ignore = set_state(motor.states[s], values[s], false);}
    }
  }
  first_cycle_ = false;
  return return_type::OK;
}

return_type DamiaoSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!active_) {return return_type::OK;}
  tx_frames_.clear();

  for (auto & motor : motors_) {
    Feedback fb;
    {
      std::lock_guard<std::mutex> lock(feedback_mutex_);
      fb = motor.feedback;
    }
    const double r = motor.reduction;
    const double q_now = (fb.raw_position + fb.turn_offset) / r + motor.offset;

    // Joint-side command; anything undeclared or not yet written (NaN) means "passive".
    double cmd[kNumCommands] = {q_now, 0.0, 0.0, 0.0, 0.0};
    bool passive = false;
    for (std::size_t c = 0; c < kNumCommands; ++c) {
      if (!motor.commands[c]) {continue;}
      double value = motor.last_command[c];
      // A non-blocking read only fails if another thread holds the handle; keep the last value.
      std::ignore = get_command(motor.commands[c], value, false);
      motor.last_command[c] = value;
      if (std::isnan(value)) {
        passive = true;
        break;
      }
      cmd[c] = value;
    }
    if (passive) {cmd[kCmdPosition] = q_now; cmd[kCmdVelocity] = cmd[kCmdEffort] = 0.0;
      cmd[kCmdKp] = cmd[kCmdKd] = 0.0;}

    // Actuator side (SimpleTransmission).
    double q = (cmd[kCmdPosition] - motor.offset) * r;
    double dq = cmd[kCmdVelocity] * r;
    double tau = cmd[kCmdEffort] / r;
    double kp = cmd[kCmdKp] / (r * r);
    double kd = cmd[kCmdKd] / (r * r);

    // The MIT position error uses the driver's internal position, which is only equal to the
    // fed-back one while it is inside +-PMAX. Outside that range a kp > 0 target is off by a
    // multiple of 2*PMAX and the motor would pull at full torque.
    if (kp > 0.0 && !(fb.tracking && std::abs(fb.turn_offset) < 1e-6)) {
      kp = 0.0;
      if (!motor.kp_blocked_logged) {
        RCLCPP_ERROR(
          get_logger(), "%s: internal position left +-%.1f rad, kp forced to 0 until it is back "
          "in range", motor.joint.c_str(), motor.pmax);
        motor.kp_blocked_logged = true;
      }
    } else if (kp > 0.0) {
      motor.kp_blocked_logged = false;
    }
    // Targets are relative to the folded position the motor reports.
    q -= fb.turn_offset;

    const std::uint32_t q_u = float_to_uint(q, -motor.pmax, motor.pmax, 16);
    const std::uint32_t dq_u = float_to_uint(dq, -motor.vmax, motor.vmax, 12);
    const std::uint32_t kp_u = float_to_uint(kp, 0.0, kKpMax, 12);
    const std::uint32_t kd_u = float_to_uint(kd, 0.0, kKdMax, 12);
    const std::uint32_t tau_u = float_to_uint(tau, -motor.tmax, motor.tmax, 12);

    hw_transport::CanFrame frame;
    frame.id = motor.can_id;
    frame.len = 8;
    frame.data = {
      static_cast<std::uint8_t>(q_u >> 8),
      static_cast<std::uint8_t>(q_u),
      static_cast<std::uint8_t>(dq_u >> 4),
      static_cast<std::uint8_t>(((dq_u & 0x0F) << 4) | ((kp_u >> 8) & 0x0F)),
      static_cast<std::uint8_t>(kp_u),
      static_cast<std::uint8_t>(kd_u >> 4),
      static_cast<std::uint8_t>(((kd_u & 0x0F) << 4) | ((tau_u >> 8) & 0x0F)),
      static_cast<std::uint8_t>(tau_u)};
    tx_frames_.push_back(frame);
  }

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

// ── Bus side ───────────────────────────────────────────────────────────────

void DamiaoSystem::on_frame(const hw_transport::CanFrame & f)
{
  if (f.extended) {return;}
  const std::uint16_t sender = static_cast<std::uint16_t>(f.data[0] | (f.data[1] << 8));
  const bool register_reply = f.data[2] == 0x33 || f.data[2] == 0x55;
  if (register_reply) {
    std::lock_guard<std::mutex> lock(register_mutex_);
    if (register_pending_ && sender == register_can_id_ && f.data[3] == register_rid_) {
      register_reply_ = RegisterReply{
        static_cast<std::uint32_t>(f.data[4]) | (static_cast<std::uint32_t>(f.data[5]) << 8) |
        (static_cast<std::uint32_t>(f.data[6]) << 16) | (static_cast<std::uint32_t>(f.data[7]) << 24),
        f.id};
      register_pending_ = false;
      register_cv_.notify_all();
      return;
    }
  }

  const auto it = by_master_id_.find(f.id);
  if (it == by_master_id_.end()) {return;}
  Motor & motor = motors_[it->second];
  // A late register reply: data[0..1] carry the CAN ID. A feedback frame there carries
  // "ID | ERR<<4" and the position's high byte, which only matches when disabled at -PMAX.
  if (register_reply && sender == motor.can_id) {return;}

  const std::uint32_t q = (static_cast<std::uint32_t>(f.data[1]) << 8) | f.data[2];
  const std::uint32_t dq = (static_cast<std::uint32_t>(f.data[3]) << 4) | (f.data[4] >> 4);
  const std::uint32_t tau = (static_cast<std::uint32_t>(f.data[4] & 0x0F) << 8) | f.data[5];

  std::lock_guard<std::mutex> lock(feedback_mutex_);
  Feedback & fb = motor.feedback;
  const double position = uint_to_float(q, -motor.pmax, motor.pmax, 16);
  // The fed-back position is folded into +-PMAX while the driver's own keeps counting. A jump
  // of more than PMAX between two frames is a crossing (it can't turn PMAX in one frame).
  if (fb.tracking && fb.count > 0) {
    const double jump = position - fb.raw_position;
    if (jump < -motor.pmax) {
      fb.turn_offset += 2.0 * motor.pmax;
    } else if (jump > motor.pmax) {
      fb.turn_offset -= 2.0 * motor.pmax;
    }
  }
  fb.raw_position = position;
  fb.velocity = uint_to_float(dq, -motor.vmax, motor.vmax, 12);
  fb.effort = uint_to_float(tau, -motor.tmax, motor.tmax, 12);
  fb.t_mos = f.data[6];
  fb.t_rotor = f.data[7];
  fb.error = (f.data[0] >> 4) & 0x0F;
  ++fb.count;
}

std::optional<DamiaoSystem::RegisterReply> DamiaoSystem::read_register(
  const Motor & motor, std::uint8_t rid, int tries)
{
  for (int attempt = 0; attempt < tries; ++attempt) {
    {
      std::lock_guard<std::mutex> lock(register_mutex_);
      register_pending_ = true;
      register_can_id_ = motor.can_id;
      register_rid_ = rid;
      register_reply_.reset();
    }
    hw_transport::CanFrame frame;
    frame.id = kRegisterChannel;
    frame.len = 8;
    frame.data = {static_cast<std::uint8_t>(motor.can_id), static_cast<std::uint8_t>(motor.can_id >> 8),
      0x33, rid, 0, 0, 0, 0};
    bus_->send(frame);

    std::unique_lock<std::mutex> lock(register_mutex_);
    if (register_cv_.wait_for(
        lock, std::chrono::milliseconds(100), [this] {return register_reply_.has_value();}))
    {
      return register_reply_;
    }
    register_pending_ = false;
  }
  return std::nullopt;
}

std::optional<DamiaoSystem::RegisterReply> DamiaoSystem::write_register(
  const Motor & motor, std::uint8_t rid, std::uint32_t raw, int tries)
{
  for (int attempt = 0; attempt < tries; ++attempt) {
    {
      std::lock_guard<std::mutex> lock(register_mutex_);
      register_pending_ = true;
      register_can_id_ = motor.can_id;
      register_rid_ = rid;
      register_reply_.reset();
    }
    hw_transport::CanFrame frame;
    frame.id = kRegisterChannel;
    frame.len = 8;
    frame.data = {static_cast<std::uint8_t>(motor.can_id), static_cast<std::uint8_t>(motor.can_id >> 8),
      0x55, rid, static_cast<std::uint8_t>(raw), static_cast<std::uint8_t>(raw >> 8),
      static_cast<std::uint8_t>(raw >> 16), static_cast<std::uint8_t>(raw >> 24)};
    bus_->send(frame);

    std::unique_lock<std::mutex> lock(register_mutex_);
    if (register_cv_.wait_for(
        lock, std::chrono::milliseconds(100), [this] {return register_reply_.has_value();}))
    {
      return register_reply_;
    }
    register_pending_ = false;
  }
  return std::nullopt;
}

bool DamiaoSystem::check_current_loop(Motor & motor)
{
  if (!(current_loop_bandwidth_ > 0.0)) {return true;}
  const auto logger = get_logger();
  const char * joint = motor.joint.c_str();
  const auto now = read_register(motor, kRegCurrentBandwidth);
  if (!now) {
    RCLCPP_ERROR(logger, "%s: couldn't read the current-loop bandwidth (I_BW, 0x18)", joint);
    return false;
  }
  const double have = as_float(now->raw);
  if (std::abs(have - current_loop_bandwidth_) < 0.5) {
    motor.current_loop_bandwidth = have;
    return true;
  }
  // The motor runs another bandwidth than the one this robot's model is measured at: set it for
  // this run (RAM only; registers are written disabled).
  send_special(motor, 0xFD);
  std::this_thread::sleep_for(std::chrono::milliseconds(10));
  const float want = static_cast<float>(current_loop_bandwidth_);
  std::uint32_t raw;
  std::memcpy(&raw, &want, sizeof(raw));
  const auto echo = write_register(motor, kRegCurrentBandwidth, raw);
  const auto back = read_register(motor, kRegCurrentBandwidth);
  if (!echo || !back || std::abs(as_float(back->raw) - want) > 0.5) {
    RCLCPP_ERROR(
      logger, "%s: the current-loop bandwidth (I_BW) is %.0f, not %.0f, and writing it failed",
      joint, have, current_loop_bandwidth_);
    return false;
  }
  motor.current_loop_bandwidth = as_float(back->raw);
  RCLCPP_WARN(
    logger, "%s: the current-loop bandwidth (I_BW) was %.0f; set to %.0f in RAM for this run. "
    "Save it to flash (dm_motor.py or DMTool) so the motor starts with it.",
    joint, have, current_loop_bandwidth_);
  return true;
}

bool DamiaoSystem::request_feedback(Motor & motor, Feedback & out)
{
  std::uint64_t before;
  {
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    before = motor.feedback.count;
  }
  for (int attempt = 0; attempt < 3; ++attempt) {
    hw_transport::CanFrame frame;  // "refresh status": a feedback frame, no motion
    frame.id = kRegisterChannel;
    frame.len = 8;
    frame.data = {static_cast<std::uint8_t>(motor.can_id), static_cast<std::uint8_t>(motor.can_id >> 8),
      0xCC, 0, 0, 0, 0, 0};
    bus_->send(frame);
    for (int i = 0; i < 50; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      std::lock_guard<std::mutex> lock(feedback_mutex_);
      if (motor.feedback.count != before) {
        out = motor.feedback;
        return true;
      }
    }
  }
  return false;
}

bool DamiaoSystem::check_position(Motor & motor)
{
  const auto logger = get_logger();
  Feedback fb;
  const auto internal = read_register(motor, kRegInternalPosition);
  if (!internal || !request_feedback(motor, fb)) {
    RCLCPP_ERROR(logger, "%s: couldn't read the driver's internal position", motor.joint.c_str());
    return false;
  }
  const double p_m = as_float(internal->raw);
  const double period = 2.0 * motor.pmax;
  const double k = std::round((p_m - fb.raw_position) / period);
  if (std::abs(p_m - fb.raw_position - k * period) > 0.05) {
    RCLCPP_ERROR(
      logger, "%s: internal position %.3f rad doesn't match the fed-back %.3f rad",
      motor.joint.c_str(), p_m, fb.raw_position);
    return false;
  }
  {
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    motor.feedback.turn_offset = k * period;
    motor.feedback.tracking = true;
  }
  if (k != 0.0) {
    RCLCPP_ERROR(
      logger, "%s: internal position %.3f rad is outside +-%.1f rad; any kp > 0 would pull toward "
      "a target off by %.1f rad. Turn it back with kp = 0 (DMTool / dm_motor.py) or power-cycle it.",
      motor.joint.c_str(), p_m, motor.pmax, k * period);
    return false;
  }
  return true;
}

void DamiaoSystem::send_special(const Motor & motor, std::uint8_t code)
{
  hw_transport::CanFrame frame;
  frame.id = motor.can_id;
  frame.len = 8;
  frame.data = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, code};
  bus_->send(frame);
}

void DamiaoSystem::disable_all()
{
  if (!bus_) {return;}
  for (const auto & motor : motors_) {send_special(motor, 0xFD);}
  std::this_thread::sleep_for(std::chrono::milliseconds(20));  // let the replies arrive
}

void DamiaoSystem::release_bus()
{
  if (bus_) {
    bus_->unsubscribe(subscription_);
    bus_.reset();
  }
}

}  // namespace damiao_hardware

PLUGINLIB_EXPORT_CLASS(damiao_hardware::DamiaoSystem, hardware_interface::SystemInterface)
