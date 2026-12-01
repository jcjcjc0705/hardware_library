#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_component_interface_params.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include "hw_transport/can_bus.hpp"

namespace oid_wheel_hardware
{

/**
 * OIDelec OID-MINI-CAN hub-motor wheel drivers, velocity mode, on any hw_transport CAN bus.
 *
 * <hardware> params:
 *   transport           hw_transport plugin of the board, e.g. dm_usb2can/Usb2Can (required)
 *   port                the board's port (required)
 *   transport.<key>     passed to the transport as <key>
 *   feedback_timeout    seconds without a speed reply before read() fails (1.0)
 *   heartbeat_period    seconds between heartbeats; keep under half the driver's timeout (0.05)
 *   max_frame_rate      frames per second sent to each wheel driver, whatever the control rate
 *                       (100); see write() for why the traffic is kept low
 * <joint> params:
 *   can_id              the driver's CAN ID (required)
 *   pole_pairs          motor pole pairs, erpm = rpm * pole_pairs (10)
 *   max_velocity        commands are clamped to +-this, rad/s at the joint (30); a measured
 *                       speed above 1.25 * max_velocity + 2 stops the wheel and fails read()
 *   accel, decel        velocity-mode ramps, rad/s^2 at the joint, sent on activation (driver's own)
 *
 * Command interface: velocity.
 * State interfaces:  position, velocity, current (A, magnitude only: the driver doesn't report
 *                    its sign), temperature_driver, voltage, error (driver fault code, 0 = none).
 * The driver needs a heartbeat or it ignores commands; this plugin sends it while active.
 */
class OidWheelSystem : public hardware_interface::SystemInterface
{
public:
  ~OidWheelSystem() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  enum State : std::size_t {
    kStPosition = 0, kStVelocity, kStCurrent, kStTemperatureDriver, kStVoltage, kStError
  };
  static constexpr std::size_t kNumStates = 6;

  /// Latest query replies, written by the bus receive thread.
  struct Replies
  {
    double erpm = 0.0;
    double position_deg = 0.0;
    double current = 0.0;
    double temperature = 0.0;
    double voltage = 0.0;
    int fault = 0;
    std::uint64_t speed_count = 0;
    std::uint64_t fault_count = 0;
    std::uint64_t frames = 0;        // every frame received on this CAN ID
    std::array<std::uint8_t, 8> last_frame{};
    std::uint8_t last_len = 0;
    bool have_position = false;
  };

  struct Wheel
  {
    std::string joint;
    std::uint16_t can_id = 0;
    double pole_pairs = 10.0;
    double max_velocity = 30.0;
    double accel = 0.0, decel = 0.0;  // 0: leave the driver's own setting
    double reduction = 1.0, offset = 0.0;
    hardware_interface::CommandInterface::SharedPtr velocity_command;
    std::array<hardware_interface::StateInterface::SharedPtr, kNumStates> states{};
    hw_transport::CanBus::SubscriptionId subscription = 0;
    Replies replies;  // guarded by replies_mutex_
    // Control-thread bookkeeping.
    std::uint64_t seen_speed_count = 0;
    rclcpp::Time last_speed_time;
    double last_command = 0.0;
    std::int32_t last_sent_erpm = 0;
    bool sent_any = false;
    std::size_t slot = 0;          // which of the 4 per-wheel slots the next frame uses
    rclcpp::Time last_frame;
    bool frames_started = false;
    std::size_t other_query = 0;
    rclcpp::Time last_heartbeat;
    bool heartbeat_started = false;
    rclcpp::Time last_command_sent;
  };

  double erpm_to_joint(const Wheel & wheel, double erpm) const;
  std::int32_t joint_to_erpm(const Wheel & wheel, double rad_s) const;
  void on_frame(Wheel & wheel, const hw_transport::CanFrame & frame);
  void send(const Wheel & wheel, std::uint8_t cmd, std::int64_t value, std::uint8_t value_bytes);
  void stop_all();
  void release_bus();

  std::vector<std::unique_ptr<Wheel>> wheels_;  // stable addresses for the RX callbacks
  std::string transport_, port_;
  hw_transport::Params transport_params_;
  double feedback_timeout_ = 1.0;
  double heartbeat_period_ = 0.05;
  double max_frame_rate_ = 100.0;

  std::shared_ptr<hw_transport::CanBus> bus_;
  std::mutex replies_mutex_;

  bool active_ = false;
  bool first_cycle_ = true;
  std::vector<hw_transport::CanFrame> tx_frames_;
  int consecutive_send_failures_ = 0;
};

}  // namespace oid_wheel_hardware
