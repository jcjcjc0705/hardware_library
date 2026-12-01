#pragma once

#include <array>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <hardware_interface/sensor_interface.hpp>
#include <hardware_interface/types/hardware_component_interface_params.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace isaac_sim_hardware
{

/**
 * ros2_control SensorInterface for the IMU of a robot simulated in Isaac Sim (hardware:=isaac).
 * It reads sensor_msgs/Imu from <topic_prefix>/imu, which imu_model_node.py makes from the step
 * gate's step_state (scene_gate.usda, 100 Hz), into the state interfaces imu_sensor_broadcaster
 * reads, so the simulated stack publishes its IMU exactly as the real robot's driver will
 * (hardware/sensors/cmp10a_imu_hardware).
 *
 * One <sensor> with the state interfaces orientation.x/y/z/w, angular_velocity.x/y/z and
 * linear_acceleration.x/y/z (any subset).
 *
 * <hardware> params:
 *   topic_prefix    "/isaac"
 *   state_timeout   seconds without an IMU message before the values become NaN (0.2), so a
 *                   stopped simulator or a scene without the step gate never looks like a robot
 *                   standing still; a consumer treats NaN as no IMU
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
  void stop();

  std::string prefix_ = "/isaac";
  double state_timeout_ = 0.2;
  std::array<hardware_interface::StateInterface::SharedPtr, kNumValues> handles_{};

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_thread_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_;

  std::mutex mutex_;
  std::array<double, kNumValues> values_{};  // orientation xyzw, angular velocity, acceleration
  rclcpp::Time last_time_;
  bool have_ = false;
  bool timeout_logged_ = false;
};

}  // namespace isaac_sim_hardware
