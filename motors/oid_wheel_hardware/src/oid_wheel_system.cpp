#include "oid_wheel_hardware/oid_wheel_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <set>
#include <thread>

#include <pluginlib/class_list_macros.hpp>

#include "hw_transport/registry.hpp"

namespace oid_wheel_hardware
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace
{
// DATA[0] of a frame (OID CAN programming manual). Integers are big-endian.
constexpr std::uint8_t kCmdHeartbeat = 0x00;
constexpr std::uint8_t kCmdCurrent = 0x01;     // int16, 10 mA
constexpr std::uint8_t kCmdSpeed = 0x02;       // int32, erpm
constexpr std::uint8_t kCmdSpeedAccel = 0x0A;  // int32, erpm/s^2
constexpr std::uint8_t kCmdQuery = 0x0F;       // 0F <item>, reply 0F <item> <value>
constexpr std::uint8_t kCmdSpeedDecel = 0x10;  // int32, erpm/s^2

constexpr std::uint8_t kQueryFault = 0;
constexpr std::uint8_t kQuerySpeed = 1;
constexpr std::uint8_t kQueryVoltage = 4;
constexpr std::uint8_t kQueryMotorCurrent = 5;
constexpr std::uint8_t kQueryTemperature = 7;
constexpr std::uint8_t kQueryPosition = 8;

constexpr double kRadPerSecPerRpm = 2.0 * M_PI / 60.0;

const std::array<std::string, 6> kStateNames = {
  "position", "velocity", "current", "temperature_driver", "voltage", "error"};

const char * fault_text(int code)
{
  static const char * texts[] = {
    "no fault", "overvoltage", "undervoltage", "current above absolute maximum",
    "MOSFET over-temperature", "MCU undervoltage", "restarted by watchdog", "SPI gate-driver error",
    "flash corrupted", "phase U current-sensor offset too large",
    "phase V current-sensor offset too large", "phase W current-sensor offset too large",
    "unbalanced phase currents", "motor config in flash corrupted",
    "application config in flash corrupted", "CANopen heartbeat error", "stall",
    "lost speed control", "following error too large", "encoder Z signal not found"};
  return code >= 0 && code < static_cast<int>(sizeof(texts) / sizeof(texts[0])) ? texts[code] :
         "unknown fault";
}

hw_transport::CanFrame make_frame(
  std::uint16_t can_id, std::uint8_t cmd, std::int64_t value, std::uint8_t value_bytes)
{
  value_bytes = std::min<std::uint8_t>(value_bytes, 7);
  hw_transport::CanFrame frame;
  frame.id = can_id;
  frame.len = static_cast<std::uint8_t>(1 + value_bytes);  // actual length, not padded to 8
  frame.data[0] = cmd;
  for (std::uint8_t i = 0; i < value_bytes; ++i) {
    frame.data[1 + i] = static_cast<std::uint8_t>(value >> (8 * (value_bytes - 1 - i)));
  }
  return frame;
}

hw_transport::CanFrame query_frame(std::uint16_t can_id, std::uint8_t item)
{
  return make_frame(can_id, kCmdQuery, item, 1);
}

std::int64_t be_signed(const std::uint8_t * p, int bytes)
{
  std::int64_t v = 0;
  for (int i = 0; i < bytes; ++i) {v = (v << 8) | p[i];}
  const std::int64_t sign = std::int64_t{1} << (8 * bytes - 1);
  return (v ^ sign) - sign;
}

std::uint64_t be_unsigned(const std::uint8_t * p, int bytes)
{
  std::uint64_t v = 0;
  for (int i = 0; i < bytes; ++i) {v = (v << 8) | p[i];}
  return v;
}
}  // namespace

OidWheelSystem::~OidWheelSystem()
{
  if (bus_) {
    if (active_) {stop_all();}
    release_bus();
  }
}

CallbackReturn OidWheelSystem::on_init(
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
    if (hw.count("heartbeat_period")) {heartbeat_period_ = std::stod(hw.at("heartbeat_period"));}
    if (hw.count("max_frame_rate")) {max_frame_rate_ = std::stod(hw.at("max_frame_rate"));}
    if (!(max_frame_rate_ > 0.0)) {
      RCLCPP_ERROR(logger, "max_frame_rate must be > 0");
      return CallbackReturn::ERROR;
    }

    std::set<std::uint32_t> ids;
    for (const auto & joint : info_.joints) {
      auto wheel = std::make_unique<Wheel>();
      wheel->joint = joint.name;
      const auto & p = joint.parameters;
      if (!p.count("can_id")) {
        RCLCPP_ERROR(logger, "joint '%s' needs the 'can_id' param", joint.name.c_str());
        return CallbackReturn::ERROR;
      }
      const auto can_id = std::stoul(p.at("can_id"), nullptr, 0);
      if (can_id < 1 || can_id > 0x7FE || !ids.insert(can_id).second) {
        RCLCPP_ERROR(logger, "joint '%s': invalid or repeated can_id", joint.name.c_str());
        return CallbackReturn::ERROR;
      }
      wheel->can_id = static_cast<std::uint16_t>(can_id);
      if (p.count("pole_pairs")) {wheel->pole_pairs = std::stod(p.at("pole_pairs"));}
      if (p.count("max_velocity")) {wheel->max_velocity = std::stod(p.at("max_velocity"));}
      if (p.count("accel")) {wheel->accel = std::stod(p.at("accel"));}
      if (p.count("decel")) {wheel->decel = std::stod(p.at("decel"));}
      if (!(wheel->pole_pairs > 0.0) || !(wheel->max_velocity > 0.0)) {
        RCLCPP_ERROR(logger, "joint '%s': pole_pairs and max_velocity must be > 0", joint.name.c_str());
        return CallbackReturn::ERROR;
      }
      for (const auto & ci : joint.command_interfaces) {
        if (ci.name != "velocity") {
          RCLCPP_ERROR(
            logger, "joint '%s': only the velocity command interface is supported, not '%s'",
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
      wheels_.push_back(std::move(wheel));
    }

    for (const auto & transmission : info_.transmissions) {
      for (const auto & tj : transmission.joints) {
        auto it = std::find_if(
          wheels_.begin(), wheels_.end(), [&](const auto & w) {return w->joint == tj.name;});
        if (it == wheels_.end()) {continue;}
        if (transmission.type != "transmission_interface/SimpleTransmission" ||
          tj.mechanical_reduction == 0.0)
        {
          RCLCPP_ERROR(
            logger, "joint '%s': only SimpleTransmission with a non-zero reduction is supported",
            tj.name.c_str());
          return CallbackReturn::ERROR;
        }
        (*it)->reduction = tj.mechanical_reduction;
        (*it)->offset = tj.offset;
      }
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger, "invalid parameter: %s", e.what());
    return CallbackReturn::ERROR;
  }

  tx_frames_.reserve(wheels_.size());
  return CallbackReturn::SUCCESS;
}

CallbackReturn OidWheelSystem::on_configure(const rclcpp_lifecycle::State &)
{
  const auto logger = get_logger();
  if (!bus_) {
    try {
      bus_ = hw_transport::acquire_can_bus(transport_, port_, transport_params_);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(logger, "%s", e.what());
      return CallbackReturn::ERROR;
    }
    for (auto & wheel : wheels_) {
      Wheel * w = wheel.get();
      w->subscription = bus_->subscribe(
        w->can_id, false, [this, w](const hw_transport::CanFrame & f) {on_frame(*w, f);});
    }
  }

  for (auto & wheel : wheels_) {
    const char * joint = wheel->joint.c_str();
    std::uint64_t before;
    {
      std::lock_guard<std::mutex> lock(replies_mutex_);
      before = wheel->replies.fault_count;
    }
    bool answered = false;
    int fault = 0;
    for (int attempt = 0; attempt < 3 && !answered; ++attempt) {
      bus_->send(query_frame(wheel->can_id, kQueryFault));
      for (int i = 0; i < 50 && !answered; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        std::lock_guard<std::mutex> lock(replies_mutex_);
        answered = wheel->replies.fault_count != before;
        fault = wheel->replies.fault;
      }
    }
    if (!answered) {
      RCLCPP_ERROR(
        logger, "%s: no reply from CAN ID %u (check power, CAN wiring and termination, can_id)",
        joint, wheel->can_id);
      release_bus();
      return CallbackReturn::ERROR;
    }
    if (fault != 0) {
      RCLCPP_ERROR(logger, "%s: driver reports fault %d: %s", joint, fault, fault_text(fault));
      release_bus();
      return CallbackReturn::ERROR;
    }
    const std::string cmd_name = wheel->joint + "/velocity";
    wheel->velocity_command = has_command(cmd_name) ? get_command_interface_handle(cmd_name) : nullptr;
    for (std::size_t s = 0; s < kNumStates; ++s) {
      const std::string name = wheel->joint + "/" + kStateNames[s];
      wheel->states[s] = has_state(name) ? get_state_interface_handle(name) : nullptr;
    }
    RCLCPP_INFO(
      logger, "%s: CAN ID %u, %.0f pole pairs, max velocity %.1f rad/s, reduction %.3f", joint,
      wheel->can_id, wheel->pole_pairs, wheel->max_velocity, wheel->reduction);
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn OidWheelSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  release_bus();
  return CallbackReturn::SUCCESS;
}

CallbackReturn OidWheelSystem::on_activate(const rclcpp_lifecycle::State &)
{
  // Current 0 clears whatever target the driver still holds, so it can't resume an old
  // command as soon as the heartbeat starts.
  stop_all();
  for (auto & wheel : wheels_) {
    if (wheel->accel > 0.0) {
      send(*wheel, kCmdSpeedAccel, joint_to_erpm(*wheel, wheel->accel), 4);
    }
    if (wheel->decel > 0.0) {
      send(*wheel, kCmdSpeedDecel, joint_to_erpm(*wheel, wheel->decel), 4);
    }
    wheel->last_command = std::numeric_limits<double>::quiet_NaN();
    wheel->sent_any = false;
    wheel->heartbeat_started = false;
    wheel->frames_started = false;
    wheel->slot = 0;
    if (wheel->velocity_command) {
      std::ignore = set_command(
        wheel->velocity_command, std::numeric_limits<double>::quiet_NaN(), true);
    }
  }
  first_cycle_ = true;
  consecutive_send_failures_ = 0;
  active_ = true;
  return CallbackReturn::SUCCESS;
}

CallbackReturn OidWheelSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  stop_all();  // the heartbeat stops with write(); the driver then releases the motor
  return CallbackReturn::SUCCESS;
}

CallbackReturn OidWheelSystem::on_shutdown(const rclcpp_lifecycle::State &)
{
  if (bus_) {
    if (active_) {stop_all();}
    active_ = false;
    release_bus();
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn OidWheelSystem::on_error(const rclcpp_lifecycle::State &)
{
  if (bus_) {
    stop_all();
    release_bus();
  }
  active_ = false;
  return CallbackReturn::SUCCESS;
}

return_type OidWheelSystem::read(const rclcpp::Time & time, const rclcpp::Duration &)
{
  for (auto & wheel : wheels_) {
    Replies r;
    {
      std::lock_guard<std::mutex> lock(replies_mutex_);
      r = wheel->replies;
    }
    const double velocity = erpm_to_joint(*wheel, r.erpm);
    if (active_) {
      if (first_cycle_ || r.speed_count != wheel->seen_speed_count) {
        wheel->seen_speed_count = r.speed_count;
        wheel->last_speed_time = time;
      } else if ((time - wheel->last_speed_time).seconds() > feedback_timeout_) {
        RCLCPP_ERROR(
          get_logger(), "%s: no speed reply for %.0f ms (frames received %lu, speed replies %lu, "
          "last frame [%u] %02X %02X %02X %02X %02X %02X)", wheel->joint.c_str(),
          (time - wheel->last_speed_time).seconds() * 1e3, static_cast<unsigned long>(r.frames),
          static_cast<unsigned long>(r.speed_count), r.last_len, r.last_frame[0], r.last_frame[1],
          r.last_frame[2], r.last_frame[3], r.last_frame[4], r.last_frame[5]);
        return return_type::ERROR;
      }
      if (r.fault != 0) {
        RCLCPP_ERROR(
          get_logger(), "%s: driver fault %d: %s", wheel->joint.c_str(), r.fault, fault_text(r.fault));
        return return_type::ERROR;
      }
      const double guard = wheel->max_velocity * 1.25 + 2.0;
      if (std::abs(velocity) > guard) {
        bus_->send(make_frame(wheel->can_id, kCmdCurrent, 0, 2));
        RCLCPP_ERROR(
          get_logger(), "%s: speed %.1f rad/s above the guard %.1f rad/s, stopped",
          wheel->joint.c_str(), velocity, guard);
        return return_type::ERROR;
      }
    }

    const double values[kNumStates] = {
      r.have_position ? (r.position_deg * M_PI / 180.0) / wheel->reduction + wheel->offset : 0.0,
      velocity, r.current, r.temperature, r.voltage, static_cast<double>(r.fault)};
    for (std::size_t s = 0; s < kNumStates; ++s) {
      if (wheel->states[s]) {std::ignore = set_state(wheel->states[s], values[s], false);}
    }
  }
  first_cycle_ = false;
  return return_type::OK;
}

return_type OidWheelSystem::write(const rclcpp::Time & time, const rclcpp::Duration &)
{
  if (!active_) {return return_type::OK;}
  tx_frames_.clear();

  // At most one frame per wheel per cycle, and at most max_frame_rate per second. Several
  // frames to the wheel driver back to back, alongside other devices' traffic on the same
  // DAMIAO USB2CAN, push the adapter into a slow mode (about 150 frames/s, replies released in
  // batches every ~48 ms) that lasts until it is power-cycled. Frames take 4 slots in turn:
  //   0, 2  control: heartbeat when due, else the speed command when it changed or is due for
  //         a resend, else a speed query
  //   1     speed query
  //   3     another query: position, fault, position, current, position, temperature, ...
  const double min_interval = 0.9 / max_frame_rate_;  // 0.9: tolerate cycle jitter
  for (auto & wheel : wheels_) {
    double command = wheel->last_command;
    if (wheel->velocity_command) {
      std::ignore = get_command(wheel->velocity_command, command, false);
      wheel->last_command = command;
    }
    if (wheel->frames_started && (time - wheel->last_frame).seconds() < min_interval) {continue;}
    wheel->last_frame = time;
    wheel->frames_started = true;

    const std::size_t slot = wheel->slot++ % 4;
    if (slot == 0 || slot == 2) {
      const bool heartbeat_due = !wheel->heartbeat_started ||
        (time - wheel->last_heartbeat).seconds() >= heartbeat_period_;
      std::int32_t erpm = 0;
      bool command_due = false;
      if (!std::isnan(command)) {
        erpm = joint_to_erpm(*wheel, std::clamp(command, -wheel->max_velocity, wheel->max_velocity));
        // The driver keeps its last target: send on change, and resend now and then in case a
        // frame was lost.
        command_due = !wheel->sent_any || erpm != wheel->last_sent_erpm ||
          (time - wheel->last_command_sent).seconds() >= 2.0 * heartbeat_period_;
      }
      if (heartbeat_due) {
        tx_frames_.push_back(make_frame(wheel->can_id, kCmdHeartbeat, 0, 0));
        wheel->last_heartbeat = time;
        wheel->heartbeat_started = true;
      } else if (command_due) {
        tx_frames_.push_back(make_frame(wheel->can_id, kCmdSpeed, erpm, 4));
        wheel->last_sent_erpm = erpm;
        wheel->last_command_sent = time;
        wheel->sent_any = true;
      } else {
        tx_frames_.push_back(query_frame(wheel->can_id, kQuerySpeed));
      }
    } else if (slot == 1) {
      tx_frames_.push_back(query_frame(wheel->can_id, kQuerySpeed));
    } else {
      static constexpr std::array<std::uint8_t, 8> kOtherQueries = {
        kQueryPosition, kQueryFault, kQueryPosition, kQueryMotorCurrent,
        kQueryPosition, kQueryTemperature, kQueryPosition, kQueryVoltage};
      tx_frames_.push_back(query_frame(wheel->can_id, kOtherQueries[wheel->other_query++ % 8]));
    }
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

void OidWheelSystem::on_frame(Wheel & wheel, const hw_transport::CanFrame & f)
{
  std::lock_guard<std::mutex> lock(replies_mutex_);
  Replies & r = wheel.replies;
  ++r.frames;
  r.last_frame = f.data;
  r.last_len = f.len;
  if (f.len < 3 || f.data[0] != kCmdQuery) {return;}
  const std::uint8_t * v = f.data.data() + 2;
  switch (f.data[1]) {
    case kQuerySpeed:
      if (f.len >= 6) {r.erpm = static_cast<double>(be_signed(v, 4)); ++r.speed_count;}
      break;
    case kQueryPosition:
      if (f.len >= 6) {r.position_deg = be_signed(v, 4) * 0.01; r.have_position = true;}
      break;
    case kQueryFault:
      if (f.len >= 4) {r.fault = static_cast<int>(be_unsigned(v, 2)); ++r.fault_count;}
      break;
    case kQueryMotorCurrent:
      if (f.len >= 4) {r.current = be_signed(v, 2) * 0.01;}
      break;
    case kQueryTemperature:
      if (f.len >= 4) {r.temperature = static_cast<double>(be_signed(v, 2));}
      break;
    case kQueryVoltage:
      if (f.len >= 4) {r.voltage = static_cast<double>(be_unsigned(v, 2));}
      break;
    default:
      break;
  }
}

double OidWheelSystem::erpm_to_joint(const Wheel & wheel, double erpm) const
{
  return erpm / wheel.pole_pairs * kRadPerSecPerRpm / wheel.reduction;
}

std::int32_t OidWheelSystem::joint_to_erpm(const Wheel & wheel, double rad_s) const
{
  return static_cast<std::int32_t>(
    std::lround(rad_s * wheel.reduction / kRadPerSecPerRpm * wheel.pole_pairs));
}

void OidWheelSystem::send(
  const Wheel & wheel, std::uint8_t cmd, std::int64_t value, std::uint8_t value_bytes)
{
  bus_->send(make_frame(wheel.can_id, cmd, value, value_bytes));
}

void OidWheelSystem::stop_all()
{
  if (!bus_) {return;}
  for (auto & wheel : wheels_) {send(*wheel, kCmdCurrent, 0, 2);}
}

void OidWheelSystem::release_bus()
{
  if (bus_) {
    for (auto & wheel : wheels_) {bus_->unsubscribe(wheel->subscription);}
    bus_.reset();
  }
}

}  // namespace oid_wheel_hardware

PLUGINLIB_EXPORT_CLASS(oid_wheel_hardware::OidWheelSystem, hardware_interface::SystemInterface)
