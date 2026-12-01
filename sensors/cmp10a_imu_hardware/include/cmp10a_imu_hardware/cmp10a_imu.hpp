#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <string>

#include <hardware_interface/sensor_interface.hpp>
#include <hardware_interface/types/hardware_component_interface_params.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include "cmp10a_imu_hardware/protocol.hpp"
#include "hw_transport/serial_port.hpp"

namespace cmp10a_imu_hardware
{

/**
 * ros2_control SensorInterface for the Yahboom CMP10A IMU on its own USB serial port
 * (cmp10a_imu_hardware/Cmp10aImu). read() takes whatever the module has sent since the last cycle,
 * without waiting, and publishes the newest complete set (acceleration, angular velocity and
 * orientation from the same output period).
 *
 * One <sensor> with the state interfaces orientation.x/y/z/w, angular_velocity.x/y/z and
 * linear_acceleration.x/y/z (any subset), in the robot's base frame: angular velocity in rad/s,
 * linear_acceleration as specific force in m/s^2 (z about +9.81 standing upright and still).
 *
 * <hardware> params:
 *   port            the IMU's serial port, e.g. /dev/ttyUSB0 (required)
 *   baud            230400; the module's setting (tools/cmp10a_ui.py changes it)
 *   state_timeout   seconds without a complete set before the values become NaN (0.1): a consumer
 *                   treats NaN as no IMU, never as a robot standing still
 *   axes            how the IMU sits: the IMU axis along the base's x, y and z ("x y z")
 *
 * configure opens the port (exclusively: tools/cmp10a_ui.py can't open it meanwhile), checks that
 * data arrives and reads RSW/RRATE/AXIS6: it fails if the module doesn't output a packet the
 * declared interfaces need. It never writes to the module. When the device goes away (unplugged),
 * the values become NaN and read() reopens the port once a second.
 */
class Cmp10aImu : public hardware_interface::SensorInterface
{
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  using Clock = std::chrono::steady_clock;
  static constexpr std::size_t kNumValues = 10;

  bool open_port(bool quiet);
  bool read_registers(std::uint8_t reg, std::array<std::uint16_t, 4> & out);
  void on_frame(const protocol::Frame & f);

  std::string port_;
  int baud_ = 230400;
  double state_timeout_ = 0.1;
  protocol::AxisMap axes_;
  std::array<hardware_interface::StateInterface::SharedPtr, kNumValues> handles_{};
  bool need_orientation_ = false;
  bool need_gyro_ = false;
  bool need_accel_ = false;

  hw_transport::SerialPort serial_;
  protocol::Parser parser_;
  std::uint8_t last_type_ = protocol::kQuaternion;   // the packet that completes a set
  std::uint8_t got_ = 0;                             // packets of the current set so far
  std::array<double, 3> accel_{};
  std::array<double, 3> gyro_{};
  std::array<double, 4> quat_{1.0, 0.0, 0.0, 0.0};
  std::array<double, kNumValues> values_{};   // orientation xyzw, angular velocity, acceleration
  Clock::time_point last_set_{};
  Clock::time_point last_open_try_{};
  bool have_set_ = false;
  bool stale_logged_ = false;
};

}  // namespace cmp10a_imu_hardware
