#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_component_interface_params.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace isaac_sim_hardware
{

/**
 * One per process, shared by every IsaacSimSystem: a node that publishes a single
 * command message and a single gains message for all registered joints, and subscribes to
 * the simulator's joint states. Isaac's ROS2SubscribeJointState node consumes one message
 * per simulation tick, so several components each publishing their own joints would
 * starve each other; aggregating keeps every joint's target fresh.
 *
 * Topics (sensor_msgs/JointState, Isaac's ROS graph with the MitGains script node):
 *   <prefix>/joint_command  position = q*, velocity = dq*, effort = feed-forward torque
 *   <prefix>/joint_gains    position = kp, velocity = kd, effort = torque limit (N*m)
 *   <prefix>/joint_states   from the simulator: position, velocity, effort
 */
class IsaacBridge
{
public:
  struct Command
  {
    double position = 0.0, velocity = 0.0, effort = 0.0, kp = 0.0, kd = 0.0, effort_limit = 0.0;
  };
  struct State
  {
    double position = 0.0, velocity = 0.0, effort = 0.0;
    bool valid = false;
  };

  /// First caller's settings win; later callers with different ones get a warning.
  static std::shared_ptr<IsaacBridge> acquire(const std::string & prefix, double publish_rate);
  ~IsaacBridge();

  /// Returns the joint's index; the same name always gets the same index.
  std::size_t register_joint(const std::string & name);
  void set_command(std::size_t index, const Command & command);
  State get_state(std::size_t index);
  /// Seconds since the last state message, or a large number if none arrived yet.
  double seconds_since_state(const rclcpp::Time & now);
  std::string prefix() const {return prefix_;}

private:
  IsaacBridge(const std::string & prefix, double publish_rate);
  void publish();
  void on_state(const sensor_msgs::msg::JointState & msg);

  std::string prefix_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread spin_thread_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr command_pub_, gains_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::mutex mutex_;
  std::vector<std::string> names_;
  std::unordered_map<std::string, std::size_t> index_;
  std::vector<Command> commands_;
  std::vector<State> states_;
  rclcpp::Time last_state_time_;
  bool have_state_ = false;
  sensor_msgs::msg::JointState last_gains_;
  rclcpp::Time last_gains_time_;
};

/**
 * ros2_control SystemInterface for a robot simulated in Isaac Sim, selected with
 * hardware:=isaac. The URDF's <ros2_control> blocks stay those of the real robot; only the
 * <hardware> element changes, so every component (one per limb/bus on the real robot) maps
 * onto the same simulated articulation through the shared IsaacBridge.
 *
 * <hardware> params:
 *   topic_prefix          "/isaac": the bridge's topics live under it
 *   publish_rate          command publish rate, Hz (50): keep at or below the simulator's tick
 *                         rate, or its subscriber queue lags behind
 *   state_timeout         seconds without simulator states before a warning (1.0); 0 = never
 *   velocity_kd           drive damping for joints that have only a velocity command, i.e.
 *                         wheels (1.0 N*m*s/rad)
 *   position_kp, position_kd
 *                         drive gains for joints with a position command but no kp/kd command
 *                         (20, 1)
 *   default_effort_limit  torque limit for joints without a URDF <limit effort> (100 N*m)
 * <joint> params (optional): kp, kd, effort_limit override the above for that joint.
 *
 * Command interfaces: any of position, velocity, effort, kp, kd. State interfaces: position,
 * velocity, effort come from the simulator; any other declared state (temperature, voltage,
 * error, ...) is published as 0.
 */
class IsaacSimSystem : public hardware_interface::SystemInterface
{
public:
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

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  enum Cmd : std::size_t { kPosition = 0, kVelocity, kEffort, kKp, kKd, kNumCommands };

  struct Joint
  {
    std::string name;
    std::size_t bridge_index = 0;
    double kp = 0.0, kd = 0.0, effort_limit = 0.0;  // used when no command interface provides them
    std::array<hardware_interface::CommandInterface::SharedPtr, kNumCommands> commands{};
    std::array<double, kNumCommands> last_command{};
    hardware_interface::StateInterface::SharedPtr position_state, velocity_state, effort_state;
    std::vector<hardware_interface::StateInterface::SharedPtr> other_states;  // always 0
  };

  void write_free();

  std::vector<Joint> joints_;
  std::string prefix_ = "/isaac";
  double publish_rate_ = 50.0;
  double state_timeout_ = 1.0;
  double velocity_kd_ = 1.0, position_kp_ = 20.0, position_kd_ = 1.0, default_effort_limit_ = 100.0;
  std::shared_ptr<IsaacBridge> bridge_;
  bool active_ = false;
  bool timeout_logged_ = false;
};

}  // namespace isaac_sim_hardware
