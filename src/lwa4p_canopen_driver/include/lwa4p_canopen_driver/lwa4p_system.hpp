/**
 * @file lwa4p_system.hpp
 * @brief ros2_control hardware interface for the SCHUNK LWA 4P over CANopen.
 */

#ifndef LWA4P_CANOPEN_DRIVER__LWA4P_SYSTEM_HPP_
#define LWA4P_CANOPEN_DRIVER__LWA4P_SYSTEM_HPP_

#include <atomic>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "hardware_interface/system_interface.hpp"
#include "lwa4p_canopen_driver/can_bus.hpp"
#include "lwa4p_canopen_driver/recorder.hpp"
#include "lwa4p_canopen_driver/sdo_client.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

/// Everything of the LWA 4P CANopen driver.
namespace lwa4p_canopen
{

/**
 * @brief ros2_control `SystemInterface` for the SCHUNK LWA 4P arm.
 *
 * The drives run in CANopen **Interpolated Position mode**, following the
 * approach of the FZI `schunk_canopen_driver` (ROS 1):
 * - every cycle (8 ms) the driver sends one RPDO per joint (controlword and
 *   position set point), then one SYNC, so all joints act at the same instant;
 * - each drive answers the SYNC with a TPDO (statusword, motor current,
 *   position), which read() uses in the next cycle.
 *
 * **Threads**
 * - *cycle thread* (cycle_loop()): sends RPDOs + SYNC on a fixed time grid,
 *   with real-time priority if allowed. The controller manager's loop jitters,
 *   so the commands from write() are extrapolated to each SYNC instant.
 * - *receive thread* (rx_loop()): stores TPDOs, forwards SDO replies and
 *   emergency (EMCY) messages.
 * - *watcher thread* (watcher_loop()): after a fault, logs the order of the
 *   emergency messages, dumps the Recorder and stops the trajectory controller.
 * - *executor thread*: the ROS services below.
 *
 * **Safety**: the drives start disabled (brakes closed). Any fault, a lost
 * TPDO, a tracking error or a joint at its current limit for too long
 * (collision) disables all joints at once (see trip()).
 *
 * **Services** of the node `lwa4p_driver` (std_srvs/Trigger):
 * - `~/enable`: reset faults, enable the joints one by one, activate the controller;
 * - `~/disable`: stop the controller and close the brakes;
 * - `~/reset`: fault reset only;
 * - `~/dump`: write the last 10 s of joint data to a CSV file.
 *
 * **URDF parameters** (`<hardware>`): `can_interface` (`can0` or `sim`),
 * `interpolation_period_ms`, `sync_thread`, `enable_settle_s`,
 * `max_velocity_deg_s`, `tracking_limit_deg`, `limit_margin_deg`,
 * `overload_fraction`, `overload_trip_s`, `trajectory_controller`,
 * `switch_service`. Per joint: `node_id`, `sign`, `offset_rad`, `max_current_a`.
 */
class Lwa4pSystem : public hardware_interface::SystemInterface
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  /// Closes the brakes and stops all threads.
  ~Lwa4pSystem() override;

  /// @name Lifecycle
  /// @{

  /// Parse the URDF parameters. No CAN traffic yet.
  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;

  /**
   * @brief Open the bus and set up the drives (via SDO).
   *
   * Checks the PDO mapping, reads position and limits, sets the current limit
   * and the interpolation period, then starts the ROS services.
   */
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous) override;

  /// Start the PDO cycle (NMT start). The drives stay disabled until `~/enable`.
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous) override;

  /// Disable all drives and stop the cycle.
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous) override;

  /// Stop everything and release the bus.
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous) override;
  /// @}

  /// @name ros2_control interfaces
  /// @{

  /// Position, velocity and effort (raw motor current, mA) of every joint.
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  /// Position command of every joint.
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  /// Start/stop following the position commands when a controller is switched.
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> & start, const std::vector<std::string> & stop) override;

  /// Copy the latest TPDO data to the state interfaces and check for faults.
  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;

  /// Hand the controllers' commands to the cycle thread.
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;
  /// @}

private:
  /// What the cycle sends as set point for a joint.
  enum Mode : int
  {
    Disabled,   ///< Set point = measured position (drive is not enabled).
    Hold,       ///< Set point = Joint::hold (during enable/disable).
    Follow      ///< Set point = command from the controller (speed/limit clamped).
  };

  /// Configuration and runtime state of one joint.
  struct Joint
  {
    /// @name Configuration
    /// @{
    std::string name;
    uint8_t node{0};                ///< CANopen node ID.
    double sign{1.0};               ///< Direction: ROS angle = sign * drive angle + offset.
    double max_current_a{0.0};      ///< > 0: written to 0x6073 at start (RAM only, lost at power off).
    double offset{0.0};             ///< Rad, added to the drive angle (kinematic calibration).
    int32_t lim_lo{0};              ///< Drive's software limit (milli-degrees).
    int32_t lim_hi{0};              ///< Drive's software limit (milli-degrees).
    double max_current_ma{0.0};     ///< The drive's current limit (0x6073), for the overload trip.
    double over_since{-1.0};        ///< Time the joint reached its current limit (-1 = not there).
    /// @}

    /// @name ros2_control interfaces
    /// @{
    double position{0.0};           ///< Rad.
    double velocity{0.0};           ///< Rad/s, low-pass filtered difference of positions.
    double effort{0.0};             ///< Raw motor current (mA).
    double command{std::numeric_limits<double>::quiet_NaN()};   ///< Rad.
    /// @}

    /// @name Latest TPDO (guarded by rx_mutex_)
    /// @{
    uint16_t status{0};             ///< Statusword.
    int16_t current{0};             ///< Motor current (mA).
    int32_t actual{0};              ///< Position (milli-degrees).
    double rx_time{0.0};            ///< When it arrived (steady clock, s).
    bool seen{false};               ///< At least one TPDO arrived.
    /// @}

    /// @name Sent every cycle
    /// @{
    std::atomic<uint16_t> controlword{0};
    std::atomic<int32_t> hold{0};   ///< Set point in Hold mode (milli-degrees).
    std::atomic<int> mode{Disabled};
    int32_t last_target{0};         ///< Set point of the previous cycle (milli-degrees).
    double last_position{0.0};      ///< Position of the previous read(), for the velocity.
    /// @}

    /// @name Last two commands from write() (guarded by cmd_mutex_)
    /// @{
    double cmd_prev{std::numeric_limits<double>::quiet_NaN()};
    double cmd_last{std::numeric_limits<double>::quiet_NaN()};
    /// @}
  };

  /// One received emergency message.
  struct Emcy
  {
    double t;           ///< Arrival time (steady clock, s).
    size_t joint;       ///< Index into joints_.
    uint16_t code;      ///< CANopen error code, e.g. 0x3222.
    uint8_t reg;        ///< Error register (0x1001).
    uint8_t vendor[5];  ///< Manufacturer-specific bytes.
  };

  /// @name Threads
  /// @{
  void rx_loop();         ///< Receive thread: TPDOs, SDO replies, EMCYs.
  void watcher_loop();    ///< Fault reporting outside the real-time path.
  void cycle_loop();      ///< Fixed-rate RPDO + SYNC cycle.
  /// @}

  /// Store an EMCY and trip if the joint was enabled.
  void on_emcy(size_t joint, const CanFrame & f);

  /**
   * @brief Disable all joints at once and schedule the fault report.
   *
   * Safe to call from any thread; only the first call after an enable
   * records the reason.
   */
  void trip(const std::string & reason);

  /**
   * @brief Send one RPDO per joint plus SYNC.
   * @param now Current time (steady clock, s).
   * @param commands Commands to follow (rad) or nullptr to use Joint::command.
   */
  void send_cycle(double now, const std::vector<double> * commands);

  /// Send a few cycles that bring every drive to "ready to switch on" (brakes closed).
  void send_shutdown_frames();

  /// Close the brakes, stop all threads, release the bus. Idempotent.
  void stop_everything();

  /// Broadcast NMT "start remote node".
  void nmt_start();

  /// @name Drive state machine
  /// @{

  /// `~/enable`: reset, Interpolated Position mode, enable every joint, start the controller.
  bool enable(std::string & message);

  /// Walk one joint through shutdown -> switch on -> enable -> interpolation active.
  bool enable_joint(Joint & j, std::string & message);

  /// Wait until `(statusword & mask) == value`; false on timeout or fault.
  bool wait_status(Joint & j, uint16_t mask, uint16_t value, double timeout, std::string & message);

  /// Close the brakes; optionally deactivate the trajectory controller first.
  void disable(bool stop_controller = true);

  /// Fault reset of all joints; true if all are ready to be enabled.
  bool reset(std::string & message);
  /// @}

  /// Activate or deactivate the trajectory controller via the controller manager.
  bool switch_arm_controller(bool activate);

  uint16_t status_of(const Joint & j);    ///< Latest statusword (locks rx_mutex_).
  int32_t actual_of(const Joint & j);     ///< Latest position (locks rx_mutex_).
  double now() const;                     ///< Steady clock in seconds.

  /// Human-readable list of the EMCYs since @p since, in arrival order.
  std::string describe_faults(double since);

  rclcpp::Logger logger_{rclcpp::get_logger("lwa4p_canopen")};

  /// @name Parameters
  /// @{
  std::string can_name_;
  std::string controller_name_;
  std::string switch_service_;
  int period_ms_{8};                  ///< Cycle and drive interpolation period.
  double enable_settle_s_{0.3};       ///< Wait after "operation enabled" (brakes opening).
  double max_step_mdeg_s_{30000.0};   ///< Set point speed clamp.
  double tracking_limit_mdeg_{8000.0};  ///< Trip if set point and position differ more.
  double limit_margin_mdeg_{2000.0};  ///< Keep this far from the drive's limits.
  /// Collision / overload: a joint at >= this fraction of its current limit for
  /// overload_trip_s_ disables everything (a blocked arm otherwise pushes until I2t trips).
  double overload_fraction_{0.9};
  double overload_trip_s_{0.6};
  /// true: SYNC from the own cycle thread, commands extrapolated to each SYNC
  /// instant; false: one cycle per write() call.
  bool sync_thread_{true};
  /// @}

  std::vector<std::unique_ptr<Joint>> joints_;
  std::unique_ptr<CanBus> bus_;
  std::unique_ptr<SdoClient> sdo_;
  std::unique_ptr<Recorder> recorder_;

  /// @name Synchronisation and state
  /// @{
  std::mutex rx_mutex_;               ///< Guards the TPDO fields of every Joint.
  std::mutex emcy_mutex_;             ///< Guards emcy_log_.
  std::vector<Emcy> emcy_log_;
  std::mutex enable_mutex_;           ///< One enable at a time.
  std::mutex trip_mutex_;             ///< Guards trip_reason_.
  std::string trip_reason_;
  std::mutex cycle_mutex_;            ///< One cycle at a time (cycle thread, shutdown frames).
  std::mutex cmd_mutex_;              ///< Guards Joint::cmd_* and the command times.
  double cmd_prev_t_{0.0};            ///< Time of the previous write() (system clock, s).
  double cmd_last_t_{0.0};            ///< Time of the last write() (system clock, s).

  std::atomic<bool> running_{false};  ///< Threads keep running.
  std::atomic<bool> cyclic_{false};   ///< PDO cycle active (between activate and deactivate).
  std::atomic<bool> enabled_{false};  ///< Drives enabled.
  std::atomic<bool> follow_{false};   ///< A controller claimed the command interfaces.
  std::atomic<bool> tripped_{false};  ///< A fault disabled the drives.
  std::atomic<bool> trip_pending_{false};  ///< watcher_loop() has to report a trip.
  std::atomic<double> trip_time_{0.0};
  bool stopped_{true};                ///< stop_everything() already ran.
  /// @}

  std::thread rx_thread_;
  std::thread watcher_thread_;
  std::thread spin_thread_;
  std::thread cycle_thread_;

  /// @name ROS
  /// @{
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  rclcpp::CallbackGroup::SharedPtr group_;
  std::vector<rclcpp::ServiceBase::SharedPtr> services_;
  rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedPtr switch_client_;
  rclcpp::TimerBase::SharedPtr stats_timer_;  ///< Logs cycle timing problems every 10 s.
  /// @}

  /// @name Cycle statistics (reset every 10 s by stats_timer_)
  /// @{
  double last_cycle_{0.0};
  std::atomic<uint32_t> cycles_{0};
  std::atomic<uint32_t> late_{0};       ///< Cycles later than 1.5 periods.
  std::atomic<uint32_t> tx_fail_{0};    ///< Frames the bus did not accept.
  std::atomic<uint32_t> clamped_{0};    ///< Set points limited by max_step_mdeg_s_.
  std::atomic<uint32_t> stale_{0};      ///< Cycles with a command older than 1.5 periods.
  std::atomic<float> cmd_age_max_{0.0F};
  std::atomic<float> dt_max_{0.0F};
  /// @}
};

}  // namespace lwa4p_canopen

#endif  // LWA4P_CANOPEN_DRIVER__LWA4P_SYSTEM_HPP_
