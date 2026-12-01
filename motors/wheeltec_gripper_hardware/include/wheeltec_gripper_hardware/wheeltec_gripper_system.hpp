#pragma once

#include <array>
#include <chrono>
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

namespace wheeltec_gripper_hardware
{

/**
 * WHEELTEC MS42DC stepper grippers, position control, on any hw_transport CAN bus.
 *
 * <hardware> params:
 *   transport           hw_transport plugin of the board, e.g. dm_usb2can/Usb2Can (required)
 *   port                the board's port (required)
 *   transport.<key>     passed to the transport as <key>
 *   speed               motor speed of every move, rad/s (20; the firmware allows 0.1-42)
 *   feedback_timeout    seconds without a status reply before read() fails (1.0)
 *   max_frame_rate      frames per second sent to each gripper, whatever the control rate (10)
 * <joint> params:
 *   can_id              the gripper's address = CAN ID of its commands, 1-18 (required)
 *   open_position       fully open, rad of the gripper motor (0.349 = 20 deg, the firmware's end)
 *   closed_position     fully closed, rad (30.788 = 1764 deg, the 4.9-turn firmware's end)
 *
 * Command interface: position (rad of the gripper motor, clamped to open..closed; NaN = none).
 * State interfaces:  position, velocity (from successive positions: the firmware reports 0
 *                    while closing), reached (1 when a move has finished at its target),
 *                    synced (1 once the firmware's target is known, see below).
 *
 * The firmware moves relative to its own target, which can't be read: a full stroke sets it
 * (open 20 deg, closed 1764 deg), each relative move adds to it, and power-up or a stop resets it
 * to 0. So the plugin starts not knowing it: the first command is a full stroke (open or closed),
 * or, for a position in between, a full open that sets it and right after it the move (the
 * firmware starts about 100 ms after a frame, so the gripper goes straight to the position).
 * After that it keeps track of the target and sends each change as a relative move. A move that has finished ("reached")
 * at a position far from the tracked target means a lost frame: the tracked target follows the
 * position and the next cycle moves again.
 * All grippers report on CAN ID 0x0A, first byte = address; keep 0x0A free on the bus.
 */
class WheeltecGripperSystem : public hardware_interface::SystemInterface
{
public:
  ~WheeltecGripperSystem() override;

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
  enum State : std::size_t {kStPosition = 0, kStVelocity, kStReached, kStSynced};
  static constexpr std::size_t kNumStates = 4;

  /// Latest status reply, written by the bus receive thread.
  struct Replies
  {
    double angle_deg = 0.0;
    double velocity_deg_s = 0.0;
    bool reached = false;
    std::uint64_t count = 0;
    std::chrono::steady_clock::time_point stamp{};
  };

  struct Gripper
  {
    std::string joint;
    std::uint8_t address = 5;
    std::int32_t open = 200, closed = 17640;   // 0.1 deg, the firmware's unit
    hardware_interface::CommandInterface::SharedPtr position_command;
    std::array<hardware_interface::StateInterface::SharedPtr, kNumStates> states{};
    Replies replies;  // guarded by replies_mutex_
    // Control-thread bookkeeping.
    std::uint64_t seen_count = 0;
    rclcpp::Time last_reply_time;
    bool synced = false;       // the firmware's target is known: tracked
    std::int32_t tracked = 0;  // 0.1 deg
    rclcpp::Time last_move;
    bool moved = false;
    std::size_t slot = 0;
    rclcpp::Time last_frame;
    bool frames_started = false;
  };

  Gripper * by_address(std::uint8_t address);
  void on_feedback(const hw_transport::CanFrame & frame);
  hw_transport::CanFrame move_frame(const Gripper & g, bool close, std::int32_t tenths) const;
  void release_bus();

  std::vector<std::unique_ptr<Gripper>> grippers_;
  std::string transport_, port_;
  hw_transport::Params transport_params_;
  double speed_ = 20.0;
  double feedback_timeout_ = 1.0;
  double max_frame_rate_ = 10.0;

  std::shared_ptr<hw_transport::CanBus> bus_;
  hw_transport::CanBus::SubscriptionId subscription_ = 0;
  std::mutex replies_mutex_;

  bool active_ = false;
  bool first_cycle_ = true;
  std::vector<hw_transport::CanFrame> tx_frames_;
  int consecutive_send_failures_ = 0;
};

}  // namespace wheeltec_gripper_hardware
