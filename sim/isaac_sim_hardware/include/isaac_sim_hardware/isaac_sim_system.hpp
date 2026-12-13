#pragma once

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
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
#include <std_msgs/msg/u_int64.hpp>

namespace isaac_sim_hardware
{

/**
 * One per process, shared by every IsaacSimSystem and IsaacSimImu: it keeps the control cycles on
 * Isaac's physics steps. The simulation time is cut into windows of 1/rate s (rate = the
 * controller_manager's; 100 Hz at 200 Hz physics: two steps each), and every control cycle reads
 * one physics step: the first step of the newest window it hasn't read. The cycle's commands go out
 * stamped with that step's simulation time. The first read() of a cycle waits for its step, so
 * controller_manager runs with hardware_synchronization.expect_blocking_read_write and the
 * simulation sets the pace: a cycle per window whatever Isaac's frames and speed. motor_model_node
 * applies a cycle's commands a fixed number of steps after the step it read and holds Isaac's step
 * back until they come, so the controllers act on the physics steps as on the real robot's clock.
 *
 * Isaac computes a frame's steps in one go, so a cycle can come a few ms of wall time after the one
 * before, where the real robot's comes 1/rate s later. A program answering the controllers'
 * states would then miss cycles it makes on the robot. With the bridge node's parameter
 * wait_for_commands (string[], topics of std_msgs/UInt64, e.g. mit_controller's
 * ~/command_received), the first read() of a cycle, having its step, also waits until every one of
 * these topics that had a message in the last 0.5 s has had one since the controllers of the
 * cycle before ran, at most until 1/rate s of wall time after the cycle before got its step. It
 * waits before any controller runs, so the cycle's own states are not out yet: whatever comes was
 * made from earlier states, as on the robot.
 *
 * Topics (sensor_msgs/JointState):
 *   <prefix>/joint_command   position = q*, velocity = dq*, effort = feed-forward torque
 *   <prefix>/joint_gains     position = kp, velocity = kd, effort = torque limit (N*m)
 *                            both once per control cycle, for every registered joint in one message
 *                            (several components each publishing their own joints would leave the
 *                            others' targets stale), stamped with the cycle's step
 *   <prefix>/motor_states    from motor_model_node, every physics step: each joint's angle and
 *                            speed (Isaac's), the torque its motor puts out, and the grippers'
 *                            motors, which are not joints of the scene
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

  /// The first caller's prefix wins; later callers with another one get a warning.
  static std::shared_ptr<IsaacBridge> acquire(const std::string & prefix);
  ~IsaacBridge();

  /// The control cycle's rate (Hz, the controller_manager's) and how long a cycle waits for its
  /// physics step (s); the first caller's values count.
  void configure(unsigned int rate, double step_wait);
  /// Returns the joint's index; the same name always gets the same index.
  std::size_t register_joint(const std::string & name);
  void set_command(std::size_t index, const Command & command);
  /// The joint's state at the current control cycle's physics step.
  State get_state(std::size_t index);
  /// Seconds since the last state message, or a large number if none arrived yet.
  double seconds_since_state(const rclcpp::Time & now);
  std::string prefix() const {return prefix_;}

  /// A component starts or stops writing every control cycle.
  void set_active(bool active);
  /// Every component's read() starts with this, `cycle` being its own counter. The first call of a
  /// control cycle (the first read() after the components wrote; while none writes, a component
  /// that read in the current cycle already) sends the cycle before's commands if some active
  /// component didn't write them, then waits for the cycle's physics step
  /// (at most step_wait s: Isaac stopped or paused, the cycle keeps the step before) and, with a
  /// new step, for the commands (wait_for_commands). Returns the step's simulation time in ns, -1
  /// before Isaac's first state.
  int64_t sync(std::uint64_t & cycle);
  /// A component wrote its commands for this control cycle; the last active one publishes.
  void wrote();
  /// Publish the commands and gains now, stamped with the current cycle's step (nothing before
  /// Isaac's first state).
  void publish();

private:
  struct Step
  {
    int64_t ns;                 // simulation time
    std::vector<State> states;  // by joint index
  };

  /// A topic of wait_for_commands.
  struct Source
  {
    std::string topic;
    rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr subscription;
    std::uint64_t count = 0;         // messages so far
    std::uint64_t count_at_run = 0;  // when the controllers of the cycle before had run
    std::chrono::steady_clock::time_point last{};  // the newest message's arrival
  };

  explicit IsaacBridge(const std::string & prefix);
  void on_state(const sensor_msgs::msg::JointState & msg);
  /// The window a simulation time falls in.
  int64_t window(int64_t ns) const;
  /// With mutex_ held: make the first step of the newest unread window the current cycle's.
  bool take_step();
  /// With mutex_ held: the controllers of the cycle have run (its commands go out).
  void controllers_ran();
  /// With mutex_ held: a source with a message in the 0.5 s before `start` hasn't had one since the
  /// controllers of the cycle before ran.
  bool commands_pending(std::chrono::steady_clock::time_point start) const;
  /// With mutex_ held, a new step taken: wait_for_commands' wait. Unlocks `lock` while it waits.
  void wait_for_commands(std::unique_lock<std::mutex> & lock);
  /// The wait's counts every 20 s, without mutex_.
  void log_command_waits();

  std::string prefix_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread spin_thread_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr command_pub_, gains_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state_sub_;

  std::mutex mutex_;
  std::condition_variable arrived_;
  std::vector<std::string> names_;
  std::unordered_map<std::string, std::size_t> index_;
  std::vector<Command> commands_;
  std::vector<State> latest_;       // the newest state of every joint
  std::vector<State> states_;       // at the current cycle's step
  std::deque<Step> steps_;          // steps no cycle read yet
  int64_t last_ns_ = -1;            // the newest state's simulation time
  int64_t step_ns_ = -1;            // the current cycle's step
  int64_t window_ = -1;             // its window
  int64_t cycle_ns_ = 0;            // 1/rate s, 0 until configured
  std::chrono::nanoseconds step_wait_{500000000};
  std::uint64_t cycle_ = 0;
  rclcpp::Time last_state_time_;
  bool have_state_ = false;
  bool stalled_ = false;            // the last cycle found no new step
  int active_ = 0;               // components writing every cycle
  int writes_ = 0;               // writes in the current cycle
  bool published_ = false;       // the current cycle went out
  bool announced_ = false;

  std::vector<Source> sources_;  // wait_for_commands, fixed once the bridge runs
  std::chrono::steady_clock::time_point last_cycle_{};  // when the cycle before got its step (wall)
  struct
  {
    std::uint64_t cycles = 0, waited = 0, timed_out = 0;
    std::chrono::nanoseconds total{0}, longest{0};
    std::chrono::steady_clock::time_point since{};
  } waits_;                      // for log_command_waits()
};

/**
 * ros2_control SystemInterface for a robot simulated in Isaac Sim, selected with
 * hardware:=isaac. The URDF's <ros2_control> blocks stay those of the real robot; only the
 * <hardware> element changes, so every component (one per limb/bus on the real robot) maps
 * onto the same simulated articulation through the shared IsaacBridge. controller_manager must run
 * with hardware_synchronization.expect_blocking_read_write: read() waits for the cycle's physics
 * step (IsaacBridge).
 *
 * <hardware> params:
 *   topic_prefix          "/isaac": the bridge's topics live under it
 *   state_timeout         seconds without motor states before a warning (1.0); 0 = never
 *   step_wait             seconds a control cycle waits for its physics step (0.5); after that it
 *                         runs on the step before (Isaac stopped or paused), so controllers still
 *                         switch and time out
 *   velocity_kd           kd sent for joints that have only a velocity command, i.e. wheels
 *                         (1.0 N*m*s/rad); motor_model_node's wheel model has its own gain
 *   position_kp, position_kd
 *                         gains sent for joints with a position command but no kp/kd command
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
  double state_timeout_ = 1.0;
  double step_wait_ = 0.5;
  double velocity_kd_ = 1.0, position_kp_ = 20.0, position_kd_ = 1.0, default_effort_limit_ = 100.0;
  std::shared_ptr<IsaacBridge> bridge_;
  std::uint64_t cycle_ = 0;
  bool active_ = false;
  bool timeout_logged_ = false;
};

}  // namespace isaac_sim_hardware
