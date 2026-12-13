#pragma once

#include <array>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <hardware_interface/sensor_interface.hpp>
#include <hardware_interface/types/hardware_component_interface_params.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "isaac_sim_hardware/isaac_sim_system.hpp"

namespace isaac_sim_hardware
{

/**
 * ros2_control SensorInterface for the IMU of a robot simulated in Isaac Sim (hardware:=isaac).
 * It reads sensor_msgs/Imu from <topic_prefix>/imu, which the scene's IMU sensor publishes after
 * every physics step (200 Hz, frame imu_link, stamped with the simulation time), into the state
 * interfaces imu_sensor_broadcaster reads, so the simulated robot publishes its IMU the way a real
 * IMU's ros2_control driver does (sensors/cmp10a_imu_hardware). Every control cycle takes the IMU of
 * the physics step the cycle reads (IsaacBridge): the IMU and the joints come from the same step.
 *
 * One <sensor> with the state interfaces orientation.x/y/z/w, angular_velocity.x/y/z and
 * linear_acceleration.x/y/z (any subset).
 *
 * <hardware> params:
 *   topic_prefix    "/isaac"
 *   state_timeout   seconds without an IMU message before the values become NaN (1.0), so a
 *                   stopped simulator never looks like a robot standing still; a consumer treats
 *                   NaN as no IMU. A frame of the simulator can take a few tenths of a second
 *                   (its window in use) while the simulation time stands still: the last values
 *                   stay valid through it
 *   step_wait       as IsaacSimSystem's (0.5)
 */
class IsaacSimImu : public hardware_interface::SensorInterface
{
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;
  ~IsaacSimImu() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  static constexpr std::size_t kNumValues = 10;
  using Values = std::array<double, kNumValues>;  // orientation xyzw, angular velocity, acceleration
  struct Sample
  {
    int64_t ns;      // simulation time
    Values values;
  };
  void stop();

  std::string prefix_ = "/isaac";
  double state_timeout_ = 1.0;
  double step_wait_ = 0.5;
  std::array<hardware_interface::StateInterface::SharedPtr, kNumValues> handles_{};
  std::shared_ptr<IsaacBridge> bridge_;
  std::uint64_t cycle_ = 0;

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_thread_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_;

  std::mutex mutex_;
  std::condition_variable arrived_;
  std::deque<Sample> samples_;    // by simulation time
  rclcpp::Time last_time_;
  bool have_ = false;
  bool timeout_logged_ = false;
};

}  // namespace isaac_sim_hardware
