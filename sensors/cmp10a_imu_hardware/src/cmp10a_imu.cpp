#include "cmp10a_imu_hardware/cmp10a_imu.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <tuple>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace cmp10a_imu_hardware
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using namespace std::chrono_literals;

namespace
{
// imu_sensor_broadcaster's names, in the order of values_.
const std::array<std::string, 10> kNames = {
  "orientation.x", "orientation.y", "orientation.z", "orientation.w",
  "angular_velocity.x", "angular_velocity.y", "angular_velocity.z",
  "linear_acceleration.x", "linear_acceleration.y", "linear_acceleration.z"};
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr std::uint8_t kGotAccel = 1, kGotGyro = 2, kGotQuat = 4;
const char * kTool = "tools/cmp10a_ui.py (ros2 run cmp10a_imu_hardware cmp10a_ui.py)";
}  // namespace

CallbackReturn Cmp10aImu::on_init(const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SensorInterface::on_init(params) != CallbackReturn::SUCCESS) {return CallbackReturn::ERROR;}
  const auto & hw = info_.hardware_parameters;
  try {
    if (!hw.count("port") || hw.at("port").empty()) {
      throw std::invalid_argument("port is required (e.g. /dev/ttyUSB0)");
    }
    port_ = hw.at("port");
    if (hw.count("baud")) {baud_ = std::stoi(hw.at("baud"));}
    if (hw.count("state_timeout")) {state_timeout_ = std::stod(hw.at("state_timeout"));}
    axes_ = protocol::AxisMap::parse(hw.count("axes") ? hw.at("axes") : "x y z");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "invalid parameter: %s", e.what());
    return CallbackReturn::ERROR;
  }
  if (info_.sensors.size() != 1) {
    RCLCPP_ERROR(get_logger(), "expected one <sensor>, got %zu", info_.sensors.size());
    return CallbackReturn::ERROR;
  }
  for (const auto & si : info_.sensors[0].state_interfaces) {
    const auto it = std::find(kNames.begin(), kNames.end(), si.name);
    if (it == kNames.end()) {
      RCLCPP_ERROR(get_logger(), "unsupported IMU state interface '%s'", si.name.c_str());
      return CallbackReturn::ERROR;
    }
    const auto i = it - kNames.begin();
    need_orientation_ |= i < 4;
    need_gyro_ |= i >= 4 && i < 7;
    need_accel_ |= i >= 7;
  }
  values_.fill(kNaN);
  return CallbackReturn::SUCCESS;
}

bool Cmp10aImu::open_port(bool quiet)
{
  try {
    serial_.open(port_, baud_);
    return true;
  } catch (const std::exception & e) {
    if (!quiet) {
      RCLCPP_ERROR(
        get_logger(), "can't open %s: %s (unplugged, or another program has it, such as %s)",
        port_.c_str(), e.what(), kTool);
    }
    return false;
  }
}

bool Cmp10aImu::read_registers(std::uint8_t reg, std::array<std::uint16_t, 4> & out)
{
  protocol::Parser parser;
  std::uint8_t buf[512];
  for (int attempt = 0; attempt < 3; ++attempt) {
    const auto cmd = protocol::read_command(reg);
    if (!serial_.write(cmd.data(), cmd.size(), 100)) {return false;}
    bool got = false;
    const auto end = Clock::now() + 300ms;
    while (!got && Clock::now() < end) {
      const ssize_t n = serial_.read(buf, sizeof buf, 20);
      if (n < 0) {return false;}
      parser.feed(buf, static_cast<std::size_t>(n), [&](const protocol::Frame & f) {
          if (f.type == protocol::kRegisters && !got) {
            for (std::size_t i = 0; i < 4; ++i) {out[i] = f.u16(i);}
            got = true;
          }
        });
    }
    if (got) {return true;}
  }
  return false;
}

CallbackReturn Cmp10aImu::on_configure(const rclcpp_lifecycle::State &)
{
  const std::string sensor = info_.sensors[0].name;
  for (std::size_t i = 0; i < kNumValues; ++i) {
    const std::string name = sensor + "/" + kNames[i];
    handles_[i] = has_state(name) ? get_state_interface_handle(name) : nullptr;
  }
  serial_.close();
  if (!open_port(false)) {return CallbackReturn::ERROR;}

  // Is the module talking, at this baud? Done as soon as one packet arrives: controller_manager's
  // loop waits while a component configures, so every ms here stalls the other devices (a DM
  // limb times out after 0.1 s). Only a silent module takes the whole 0.3 s, and then fails.
  serial_.flush();
  protocol::Parser parser;
  int frames = 0;
  std::uint8_t buf[512];
  const auto start = Clock::now();
  while (frames == 0 && Clock::now() - start < 300ms) {
    const ssize_t n = serial_.read(buf, sizeof buf, 20);
    if (n < 0) {
      RCLCPP_ERROR(get_logger(), "%s failed while reading", port_.c_str());
      serial_.close();
      return CallbackReturn::ERROR;
    }
    parser.feed(buf, static_cast<std::size_t>(n), [&](const protocol::Frame &) {++frames;});
  }
  if (frames == 0) {
    RCLCPP_ERROR(
      get_logger(), "no IMU data on %s at %d baud in 0.3 s (%zu bad checksums): wrong baud? %s finds "
      "the module's", port_.c_str(), baud_, parser.checksum_errors(), kTool);
    serial_.close();
    return CallbackReturn::ERROR;
  }

  std::array<std::uint16_t, 4> regs{}, axis6{};
  if (!read_registers(protocol::kRegRsw, regs)) {
    RCLCPP_ERROR(get_logger(), "%s: the module doesn't answer a register read (RSW, 0x02)", port_.c_str());
    serial_.close();
    return CallbackReturn::ERROR;
  }
  const std::uint16_t rsw = regs[0];
  const double rate = protocol::rate_hz(regs[1]);
  std::string missing;
  if (need_accel_ && !(rsw >> 1 & 1u)) {missing += " acceleration (0x51)";}
  if (need_gyro_ && !(rsw >> 2 & 1u)) {missing += " angular velocity (0x52)";}
  if (need_orientation_ && !(rsw >> 9 & 1u)) {missing += " quaternion (0x59)";}
  if (!missing.empty()) {
    RCLCPP_ERROR(
      get_logger(), "the module doesn't output%s (RSW 0x%04X): turn it on with %s", missing.c_str(),
      rsw, kTool);
    serial_.close();
    return CallbackReturn::ERROR;
  }
  last_type_ = protocol::last_type(rsw);
  const bool six_axis = read_registers(protocol::kRegAxis6, axis6) && axis6[0] == 1;

  const double took = std::chrono::duration<double>(Clock::now() - start).count() * 1e3;
  RCLCPP_INFO(
    get_logger(), "%s: %s at %d baud, %.0f Hz, %s, axes \"%s\" (checked in %.0f ms)", sensor.c_str(),
    port_.c_str(), baud_, rate, six_axis ? "6-axis" : "9-axis",
    info_.hardware_parameters.count("axes") ? info_.hardware_parameters.at("axes").c_str() : "x y z", took);
  if (rate < 100.0) {
    RCLCPP_WARN(get_logger(), "output rate %.1f Hz is below 100 Hz (the controller rate); %s sets it",
      rate, kTool);
  }
  if (!six_axis) {
    RCLCPP_WARN(
      get_logger(), "the module runs the 9-axis algorithm: its heading follows the magnetometer, "
      "which sits near the motors; %s switches it to 6-axis", kTool);
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn Cmp10aImu::on_activate(const rclcpp_lifecycle::State &)
{
  serial_.flush();
  parser_.reset();
  got_ = 0;
  have_set_ = false;
  stale_logged_ = false;
  values_.fill(kNaN);
  last_set_ = Clock::now();
  return CallbackReturn::SUCCESS;
}

CallbackReturn Cmp10aImu::on_cleanup(const rclcpp_lifecycle::State &)
{
  serial_.close();
  return CallbackReturn::SUCCESS;
}

CallbackReturn Cmp10aImu::on_shutdown(const rclcpp_lifecycle::State &)
{
  serial_.close();
  return CallbackReturn::SUCCESS;
}

void Cmp10aImu::on_frame(const protocol::Frame & f)
{
  const auto & d = f.data;
  switch (f.type) {
    case protocol::kAccel:
      accel_ = axes_.vector({d[0] * protocol::kAccelScale, d[1] * protocol::kAccelScale,
          d[2] * protocol::kAccelScale});
      got_ |= kGotAccel;
      break;
    case protocol::kGyro:
      gyro_ = axes_.vector({d[0] * protocol::kGyroScale, d[1] * protocol::kGyroScale,
          d[2] * protocol::kGyroScale});
      got_ |= kGotGyro;
      break;
    case protocol::kQuaternion:
      quat_ = axes_.orientation({d[0] * protocol::kQuaternionScale, d[1] * protocol::kQuaternionScale,
          d[2] * protocol::kQuaternionScale, d[3] * protocol::kQuaternionScale});
      got_ |= kGotQuat;
      break;
    default:
      break;
  }
  if (f.type != last_type_) {return;}
  const std::uint8_t need = (need_accel_ ? kGotAccel : 0) | (need_gyro_ ? kGotGyro : 0) |
    (need_orientation_ ? kGotQuat : 0);
  if ((got_ & need) == need) {
    values_ = {quat_[1], quat_[2], quat_[3], quat_[0], gyro_[0], gyro_[1], gyro_[2],
      accel_[0], accel_[1], accel_[2]};
    last_set_ = Clock::now();
    have_set_ = true;
  }
  got_ = 0;
}

return_type Cmp10aImu::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  const auto now = Clock::now();
  if (!serial_.is_open() && now - last_open_try_ >= 1s) {
    last_open_try_ = now;
    if (open_port(true)) {
      parser_.reset();
      got_ = 0;
      RCLCPP_INFO(get_logger(), "%s is back", port_.c_str());
    }
  }
  if (serial_.is_open()) {
    std::uint8_t buf[512];
    for (int i = 0; i < 16; ++i) {   // 200 Hz x 4 packets is about 90 bytes per 10 ms cycle
      const ssize_t n = serial_.read(buf, sizeof buf, 0);
      if (n == 0) {break;}
      if (n < 0) {
        RCLCPP_ERROR(get_logger(), "lost %s (unplugged?): NaN until it is back", port_.c_str());
        serial_.close();
        last_open_try_ = now;
        break;
      }
      parser_.feed(buf, static_cast<std::size_t>(n), [this](const protocol::Frame & f) {on_frame(f);});
    }
  }

  const double age = std::chrono::duration<double>(Clock::now() - last_set_).count();
  const bool fresh = have_set_ && age <= state_timeout_;
  if (!fresh && !stale_logged_ && age > state_timeout_) {
    RCLCPP_WARN(
      get_logger(), "no IMU data from %s for %.2f s: publishing NaN", port_.c_str(), age);
    stale_logged_ = true;
  } else if (fresh && stale_logged_) {
    RCLCPP_INFO(get_logger(), "IMU data back from %s", port_.c_str());
    stale_logged_ = false;
  }
  for (std::size_t i = 0; i < kNumValues; ++i) {
    if (handles_[i]) {std::ignore = set_state(handles_[i], fresh ? values_[i] : kNaN, false);}
  }
  return return_type::OK;
}

}  // namespace cmp10a_imu_hardware

PLUGINLIB_EXPORT_CLASS(cmp10a_imu_hardware::Cmp10aImu, hardware_interface::SensorInterface)
