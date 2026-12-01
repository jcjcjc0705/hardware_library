#pragma once

#include <array>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_component_interface_params.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include "hw_transport/can_bus.hpp"

namespace damiao_hardware
{

/**
 * DAMIAO (DM) joint motors in MIT mode, on any hw_transport CAN bus.
 *
 * <hardware> params:
 *   transport           hw_transport plugin of the board, e.g. dm_usb2can/Usb2Can (required)
 *   port                the board's port, e.g. /dev/ttyACM0 (required)
 *   transport.<key>     passed to the transport as <key>, e.g. transport.baudrate
 *   feedback_timeout    seconds without feedback from a motor before read() fails (1.0)
 *   current_loop_bandwidth  the current-loop bandwidth (register I_BW, 0x18) every motor must
 *                       have, e.g. 2000; not set: not checked. A motor with another value gets
 *                       it written to RAM (not flash) at configure, with a warning; if that
 *                       fails, configure fails.
 * <joint> params:
 *   can_id              the motor's CAN ID (ESC_ID), 1-15 (required)
 *   master_id           the motor's Master ID (MST_ID), the ID it replies on (required)
 *
 * Command interfaces: position, velocity, effort, kp, kd (any subset).
 * State interfaces:   position, velocity, effort, temperature (coil), temperature_driver
 *                     (MOS), error (0 normal, otherwise the motor's ERR code).
 * Joint-side SI units; a <transmission> of type transmission_interface/SimpleTransmission
 * on the joint (mechanical_reduction, offset) is applied.
 */
class DamiaoSystem : public hardware_interface::SystemInterface
{
public:
  ~DamiaoSystem() override;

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
  enum Command : std::size_t { kCmdPosition = 0, kCmdVelocity, kCmdEffort, kCmdKp, kCmdKd };
  enum State : std::size_t {
    kStPosition = 0, kStVelocity, kStEffort, kStTemperature, kStTemperatureDriver, kStError
  };
  static constexpr std::size_t kNumCommands = 5;
  static constexpr std::size_t kNumStates = 6;

  /// Latest feedback of one motor, written by the bus receive thread.
  struct Feedback
  {
    double raw_position = 0.0;  // as sent: folded into [-PMAX, PMAX]
    double turn_offset = 0.0;   // driver's internal position = raw_position + turn_offset
    bool tracking = false;      // turn_offset is known
    double velocity = 0.0;
    double effort = 0.0;
    int t_mos = 0;
    int t_rotor = 0;
    int error = 0;              // ERR nibble: 0 disabled, 1 enabled, >= 2 fault
    std::uint64_t count = 0;    // frames received so far
  };

  struct Motor
  {
    std::string joint;
    std::uint16_t can_id = 0;
    std::uint16_t master_id = 0;
    double pmax = 12.5, vmax = 20.0, tmax = 200.0;  // read from the motor in on_configure
    double current_loop_bandwidth = 0.0;            // I_BW as running, if checked
    double reduction = 1.0;     // SimpleTransmission: actuator = (joint - offset) * reduction
    double offset = 0.0;
    std::array<hardware_interface::CommandInterface::SharedPtr, kNumCommands> commands{};
    std::array<hardware_interface::StateInterface::SharedPtr, kNumStates> states{};
    Feedback feedback;          // guarded by feedback_mutex_
    // Control-thread bookkeeping.
    std::array<double, kNumCommands> last_command{};
    std::uint64_t seen_count = 0;
    rclcpp::Time last_feedback_time;
    bool kp_blocked_logged = false;
  };

  /// Register access on the 0x7FF channel (configure/activate only, never in the loop).
  struct RegisterReply
  {
    std::uint32_t raw = 0;
    std::uint32_t frame_id = 0;  // the ID the reply came on = the motor's actual Master ID
  };
  std::optional<RegisterReply> read_register(const Motor & motor, std::uint8_t rid, int tries = 3);
  /// Writes RAM only (0x55); the reply echoes the value the motor took.
  std::optional<RegisterReply> write_register(
    const Motor & motor, std::uint8_t rid, std::uint32_t raw, int tries = 3);
  bool check_current_loop(Motor & motor);
  bool request_feedback(Motor & motor, Feedback & out);

  void on_frame(const hw_transport::CanFrame & frame);
  void send_special(const Motor & motor, std::uint8_t code);  // FF..FF <code>
  void disable_all();
  void release_bus();
  bool check_position(Motor & motor);

  std::vector<Motor> motors_;
  std::unordered_map<std::uint32_t, std::size_t> by_master_id_;
  std::string transport_, port_;
  hw_transport::Params transport_params_;
  double feedback_timeout_ = 1.0;
  double current_loop_bandwidth_ = 0.0;  // 0: not checked

  std::shared_ptr<hw_transport::CanBus> bus_;
  hw_transport::CanBus::SubscriptionId subscription_ = 0;
  std::mutex feedback_mutex_;

  std::mutex register_mutex_;
  std::condition_variable register_cv_;
  bool register_pending_ = false;
  std::uint16_t register_can_id_ = 0;
  std::uint8_t register_rid_ = 0;
  std::optional<RegisterReply> register_reply_;

  bool active_ = false;
  bool first_cycle_ = true;
  std::vector<hw_transport::CanFrame> tx_frames_;
  int consecutive_send_failures_ = 0;
};

}  // namespace damiao_hardware
