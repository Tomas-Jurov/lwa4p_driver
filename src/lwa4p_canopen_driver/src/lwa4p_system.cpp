/**
 * @file lwa4p_system.cpp
 * @brief Implementation of the LWA 4P ros2_control hardware interface.
 *
 * Reading guide:
 * 1. on_init() / on_configure() / on_activate(): parameters, drive setup, start.
 * 2. rx_loop(): what comes back from the drives.
 * 3. cycle_loop() and send_cycle(): what is sent every 8 ms.
 * 4. read() / write(): the ros2_control side.
 * 5. enable() / enable_joint() / disable() / reset(): the CiA 402 state machine.
 * 6. trip() / watcher_loop(): what happens on a fault.
 */

#include "lwa4p_canopen_driver/lwa4p_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <pthread.h>
#include <time.h>
#include <stdexcept>
#include <utility>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "lwa4p_canopen_driver/canopen.hpp"
#include "pluginlib/class_list_macros.hpp"

using hardware_interface::CommandInterface;
using hardware_interface::HW_IF_EFFORT;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;
using hardware_interface::return_type;
using hardware_interface::StateInterface;

namespace lwa4p_canopen
{
namespace
{
using namespace canopen;   // NOLINT: protocol constants (kCw*, kSw*, ...)

constexpr double kMdegToRad = M_PI / 180000.0;  ///< Drive units (milli-degrees) to rad.
constexpr double kRxTimeout = 0.2;              ///< s without a TPDO from an enabled joint: trip.
constexpr double kCommutationTimeout = 20.0;    ///< s allowed for the commutation search.
constexpr double kVelocityFilter = 0.3;         ///< Low-pass factor of the velocity estimate.
constexpr int kCyclePriority = 80;              ///< SCHED_FIFO priority of the cycle thread.

/// Sleep for @p ms milliseconds.
void sleep_ms(int ms) {std::this_thread::sleep_for(std::chrono::milliseconds(ms));}

/// Format @p v as hex with @p width digits, e.g. "0x3222".
std::string hex(uint32_t v, int width = 4)
{
  char s[16];
  std::snprintf(s, sizeof(s), "0x%0*X", width, v);
  return s;
}

/// Explanation of an EMCY error code ("" if unknown).
const char * emcy_text(uint16_t code)
{
  switch (code) {
    case kEmcyUndervoltage: return "DC-link undervoltage: the motor supply sagged";
    case kEmcyCommutation: return "commutation error";
    case kEmcyFollowingError: return "following error";
    case kEmcyHeartbeat: return "CAN heartbeat/guarding lost";
    case kEmcyBusOff: return "CAN bus-off recovered";
    default: return "";
  }
}

/// Explanation of the first SCHUNK vendor byte of an EMCY ("" if unknown).
const char * vendor_text(uint8_t code)
{
  switch (code) {
    case 0x74: return "SCHUNK: motor voltage low";
    case 0xDD: return "SCHUNK: cannot commutate";
    default: return "";
  }
}

/// URDF parameter @p key, or @p fallback if it is not set.
std::string param(
  const std::unordered_map<std::string, std::string> & params, const std::string & key,
  const std::string & fallback)
{
  auto it = params.find(key);
  return it == params.end() ? fallback : it->second;
}
}  // namespace

double Lwa4pSystem::now() const
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

Lwa4pSystem::~Lwa4pSystem() {stop_everything();}

Lwa4pSystem::CallbackReturn Lwa4pSystem::on_init(const hardware_interface::HardwareInfo & info)
{
  if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  if (info.joints.empty() || info.joints.size() > kMaxJoints) {
    RCLCPP_FATAL(logger_, "expected 1..%zu joints, got %zu", kMaxJoints, info.joints.size());
    return CallbackReturn::ERROR;
  }
  const auto & p = info.hardware_parameters;
  try {
    can_name_ = param(p, "can_interface", "can0");
    controller_name_ = param(p, "trajectory_controller", "arm_controller");
    switch_service_ = param(p, "switch_service", "/controller_manager/switch_controller");
    period_ms_ = std::stoi(param(p, "interpolation_period_ms", "8"));
    sync_thread_ = param(p, "sync_thread", "true") == "true";
    enable_settle_s_ = std::stod(param(p, "enable_settle_s", "0.3"));
    max_step_mdeg_s_ = 1000.0 * std::stod(param(p, "max_velocity_deg_s", "30"));
    tracking_limit_mdeg_ = 1000.0 * std::stod(param(p, "tracking_limit_deg", "8"));
    overload_fraction_ = std::stod(param(p, "overload_fraction", "0.9"));
    overload_trip_s_ = std::stod(param(p, "overload_trip_s", "0.6"));
    limit_margin_mdeg_ = 1000.0 * std::stod(param(p, "limit_margin_deg", "2"));
    for (const auto & j : info.joints) {
      auto joint = std::make_unique<Joint>();
      joint->name = j.name;
      joint->node = static_cast<uint8_t>(std::stoi(j.parameters.at("node_id")));
      joint->sign = std::stod(param(j.parameters, "sign", "1.0"));
      joint->max_current_a = std::stod(param(j.parameters, "max_current_a", "0"));
      // encoder zero error from the kinematic calibration: true angle = reported + offset
      joint->offset = std::stod(param(j.parameters, "offset_rad", "0"));
      joints_.push_back(std::move(joint));
    }
  } catch (const std::exception & e) {
    RCLCPP_FATAL(logger_, "bad ros2_control parameter: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

std::vector<StateInterface> Lwa4pSystem::export_state_interfaces()
{
  std::vector<StateInterface> out;
  for (auto & j : joints_) {
    out.emplace_back(j->name, HW_IF_POSITION, &j->position);
    out.emplace_back(j->name, HW_IF_VELOCITY, &j->velocity);
    out.emplace_back(j->name, HW_IF_EFFORT, &j->effort);
  }
  return out;
}

std::vector<CommandInterface> Lwa4pSystem::export_command_interfaces()
{
  std::vector<CommandInterface> out;
  for (auto & j : joints_) {
    out.emplace_back(j->name, HW_IF_POSITION, &j->command);
  }
  return out;
}

Lwa4pSystem::CallbackReturn Lwa4pSystem::on_configure(const rclcpp_lifecycle::State &)
{
  std::vector<uint8_t> ids;
  std::vector<std::string> names;
  for (const auto & j : joints_) {
    ids.push_back(j->node);
    names.push_back(j->name);
  }
  try {
    bus_ = make_can_bus(can_name_, ids);
    sdo_ = std::make_unique<SdoClient>(*bus_);
    recorder_ = std::make_unique<Recorder>(static_cast<size_t>(10000 / period_ms_), names);
    running_ = true;
    stopped_ = false;
    rx_thread_ = std::thread(&Lwa4pSystem::rx_loop, this);
    if (sync_thread_) {
      cycle_thread_ = std::thread(&Lwa4pSystem::cycle_loop, this);
    }

    // 1. PDO mapping, position limits and current position of every joint
    for (auto & j : joints_) {
      // the factory PDO mapping is what this driver relies on
      for (uint8_t i = 0; i < 3; ++i) {
        if (sdo_->read(j->node, kRpdo1Mapping, i + 1) != kRpdo1Map[i] ||
          sdo_->read(j->node, kTpdo1Mapping, i + 1) != kTpdo1Map[i])
        {
          throw std::runtime_error(
                  j->name + ": unexpected PDO mapping (not the SCHUNK factory mapping)");
        }
      }
      const auto lo = static_cast<int32_t>(sdo_->read(j->node, kSoftwarePositionLimit, 1));
      const auto hi = static_cast<int32_t>(sdo_->read(j->node, kSoftwarePositionLimit, 2));
      j->lim_lo = std::min(lo, hi);
      j->lim_hi = std::max(lo, hi);
      const auto raw = static_cast<int32_t>(sdo_->read(j->node, kPositionActual, 0));
      {
        std::lock_guard<std::mutex> lock(rx_mutex_);
        j->actual = raw;
      }
      j->last_target = raw;
      j->position = j->sign * raw * kMdegToRad + j->offset;
      j->last_position = j->position;
      j->command = j->position;
      RCLCPP_INFO(
        logger_, "%s: node %d at %.2f deg, limits %.0f..%.0f deg", j->name.c_str(), j->node,
        raw / 1000.0, j->lim_lo / 1000.0, j->lim_hi / 1000.0);
    }
    // 2. current limit (0x6073, per mille of the rated current 0x6075). The factory value
    // lets an ERB 145 draw 18.7 A, more than a weak 24 V supply delivers: a fast
    // move of joint 2 or 3 then pulls the DC link of all drives into undervoltage.
    // Not stored (no 0x1010): a power cycle restores the factory value.
    for (auto & j : joints_) {
      const auto rated_ma = sdo_->try_read(j->node, kMotorRatedCurrent, 0);
      const auto before = sdo_->try_read(j->node, kMaxCurrent, 0);
      if (!rated_ma || !before || *rated_ma == 0) {
        if (j->max_current_a > 0.0) {
          throw std::runtime_error(j->name + ": no 0x6073/0x6075, cannot set max_current_a");
        }
        continue;
      }
      if (j->max_current_a > 0.0) {
        const auto permille = static_cast<uint32_t>(
          std::lround(std::clamp(j->max_current_a * 1e6 / *rated_ma, 100.0, 3000.0)));
        sdo_->write(j->node, kMaxCurrent, 0, permille, 2);
      }
      const uint32_t now_pm = sdo_->read(j->node, kMaxCurrent, 0) & 0xFFFF;
      j->max_current_ma = now_pm * *rated_ma / 1000.0;
      RCLCPP_INFO(
        logger_, "%s: max current %.1f A (before %.1f A)", j->name.c_str(),
        now_pm * *rated_ma / 1e6, (*before & 0xFFFF) * *rated_ma / 1e6);
    }
    // 3. the interpolation period of the drives (value * 10^exponent s) must match the cycle
    for (auto & j : joints_) {
      const auto value = static_cast<int8_t>(sdo_->read(j->node, kInterpolationTimePeriod, 1));
      const auto exp = static_cast<int8_t>(sdo_->read(j->node, kInterpolationTimePeriod, 2));
      if (value != period_ms_ || exp != -3) {
        sdo_->write(j->node, kInterpolationTimePeriod, 1, static_cast<uint32_t>(period_ms_), 1);
        sdo_->write(j->node, kInterpolationTimePeriod, 2, static_cast<uint8_t>(-3), 1);
      }
    }
  } catch (const std::exception & e) {
    RCLCPP_FATAL(logger_, "%s", e.what());
    stop_everything();
    return CallbackReturn::ERROR;
  }

  // 4. ROS node with the services; no global arguments: a __node remap of the controller manager must not rename this node
  node_ = std::make_shared<rclcpp::Node>(
    "lwa4p_driver", rclcpp::NodeOptions().use_global_arguments(false));
  group_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  using Trigger = std_srvs::srv::Trigger;
  auto add = [this](const char * name, auto fn) {
      services_.push_back(
        node_->create_service<Trigger>(
          std::string("~/") + name,
          [fn](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {fn(*res);},
          rmw_qos_profile_services_default, group_));
    };
  add("enable", [this](Trigger::Response & r) {r.success = enable(r.message);});
  add(
    "disable", [this](Trigger::Response & r) {
      disable();
      r.success = true;
      r.message = "all joints disabled (brakes closed)";
    });
  add("reset", [this](Trigger::Response & r) {r.success = reset(r.message);});
  add(
    "dump", [this](Trigger::Response & r) {
      r.message = recorder_->dump("manual", {"requested with ~/dump"});
      r.success = true;
    });
  switch_client_ = node_->create_client<controller_manager_msgs::srv::SwitchController>(
    switch_service_, rmw_qos_profile_services_default, group_);
  // timing statistics, logged only if something was wrong in the last 10 s
  stats_timer_ = node_->create_wall_timer(
    std::chrono::seconds(10), [this]() {
      const uint32_t n = cycles_.exchange(0);
      const float worst = dt_max_.exchange(0.0F);
      const uint32_t late = late_.exchange(0);
      const uint32_t fail = tx_fail_.exchange(0);
      const uint32_t clamp = clamped_.exchange(0);
      const uint32_t stale = stale_.exchange(0);
      const float age = cmd_age_max_.exchange(0.0F);
      if (late || fail || clamp || stale) {
        RCLCPP_WARN(
          logger_, "last 10 s: %u cycles, worst %.1f ms, %u late (>%.0f ms), %u CAN send failures, "
          "%u speed-clamped setpoints, %u cycles with an old command (oldest %.1f ms)",
          n, worst, late, 1.5 * period_ms_, fail, clamp, stale, age);
      }
    }, group_);
  executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>(
    rclcpp::ExecutorOptions(), 3);
  executor_->add_node(node_);
  spin_thread_ = std::thread([this]() {executor_->spin();});
  watcher_thread_ = std::thread(&Lwa4pSystem::watcher_loop, this);
  return CallbackReturn::SUCCESS;
}

Lwa4pSystem::CallbackReturn Lwa4pSystem::on_activate(const rclcpp_lifecycle::State &)
{
  // operational + controlword 0: PDOs run (joint_states), power stage off, brakes closed
  nmt_start();
  last_cycle_ = now();
  cyclic_ = true;
  RCLCPP_INFO(
    logger_, "%zu joints on %s, %d ms cycle. Drives DISABLED - call "
    "'ros2 service call /lwa4p_driver/enable std_srvs/srv/Trigger'",
    joints_.size(), can_name_.c_str(), period_ms_);
  return CallbackReturn::SUCCESS;
}

Lwa4pSystem::CallbackReturn Lwa4pSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  disable(false);                   // the controller manager is already busy with this
  cyclic_ = false;
  return CallbackReturn::SUCCESS;
}

Lwa4pSystem::CallbackReturn Lwa4pSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  stop_everything();
  return CallbackReturn::SUCCESS;
}

void Lwa4pSystem::nmt_start()
{
  CanFrame f;
  f.id = kNmt;
  f.dlc = 2;
  f.data[0] = kNmtStart;
  f.data[1] = 0x00;                 // 0 = all nodes
  bus_->send(f);
  sleep_ms(50);
}

void Lwa4pSystem::send_shutdown_frames()
{
  if (!bus_) {
    return;
  }
  // "switched on" first, then "ready to switch on": the brakes close at the current position
  for (uint16_t cw : {kCwSwitchOn, kCwShutdown}) {
    for (int k = 0; k < 5; ++k) {
      for (auto & j : joints_) {
        CanFrame f;
        f.id = kRpdo1 + j->node;
        f.dlc = 8;
        const int32_t t = actual_of(*j);
        std::memcpy(f.data, &cw, 2);
        std::memcpy(f.data + 4, &t, 4);
        bus_->send(f);
      }
      CanFrame sync;
      sync.id = kSync;
      bus_->send(sync);
      sleep_ms(period_ms_);
    }
  }
}

void Lwa4pSystem::stop_everything()
{
  if (stopped_) {
    return;
  }
  stopped_ = true;
  cyclic_ = false;
  {
    std::lock_guard<std::mutex> lock(cycle_mutex_);   // let a running cycle finish
  }
  send_shutdown_frames();           // brakes closed whatever happened before
  running_ = false;
  if (executor_) {
    executor_->cancel();
  }
  for (std::thread * t : {&spin_thread_, &watcher_thread_, &cycle_thread_, &rx_thread_}) {
    if (t->joinable()) {
      t->join();
    }
  }
  services_.clear();
  stats_timer_.reset();
  switch_client_.reset();
  executor_.reset();
  node_.reset();
  sdo_.reset();
  bus_.reset();
}

void Lwa4pSystem::rx_loop()
{
  CanFrame f;
  while (running_) {
    if (!bus_->receive(f, 50)) {
      continue;
    }
    if (f.id > kSdoResponse && f.id < kSdoResponse + 0x80) {
      sdo_->on_frame(f);
      continue;
    }
    for (size_t i = 0; i < joints_.size(); ++i) {
      auto & j = *joints_[i];
      if (f.id == kTpdo1 + j.node && f.dlc >= 8) {
        // TPDO 1: statusword (2 bytes), current (2), position (4)
        std::lock_guard<std::mutex> lock(rx_mutex_);
        std::memcpy(&j.status, f.data, 2);
        std::memcpy(&j.current, f.data + 2, 2);
        std::memcpy(&j.actual, f.data + 4, 4);
        j.rx_time = now();
        j.seen = true;
        break;
      }
      if (f.id == kEmcy + j.node) {
        on_emcy(i, f);
        break;
      }
    }
  }
}

void Lwa4pSystem::on_emcy(size_t joint, const CanFrame & f)
{
  Emcy e{};
  e.t = now();
  e.joint = joint;
  std::memcpy(&e.code, f.data, 2);
  e.reg = f.data[2];
  std::memcpy(e.vendor, f.data + 3, 5);
  if (e.code == 0) {
    return;                         // "error reset" message
  }
  {
    std::lock_guard<std::mutex> lock(emcy_mutex_);
    emcy_log_.push_back(e);
  }
  if (joints_[joint]->mode.load() != Disabled) {
    trip("EMCY from " + joints_[joint]->name + ": " + hex(e.code));
  }
}

void Lwa4pSystem::trip(const std::string & reason)
{
  // first the drives (picked up by the next cycle), everything else later in watcher_loop()
  for (auto & j : joints_) {
    j->controlword = kCwShutdown;
    j->mode = Disabled;
  }
  enabled_ = false;
  if (tripped_.exchange(true)) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(trip_mutex_);
    trip_reason_ = reason;
  }
  trip_time_ = now();
  trip_pending_ = true;
}

std::string Lwa4pSystem::describe_faults(double since)
{
  std::lock_guard<std::mutex> lock(emcy_mutex_);
  std::vector<Emcy> events;
  for (const auto & e : emcy_log_) {
    if (e.t >= since) {
      events.push_back(e);
    }
  }
  if (events.empty()) {
    return "no EMCY message received";
  }
  std::stable_sort(
    events.begin(), events.end(), [](const Emcy & a, const Emcy & b) {return a.t < b.t;});
  std::string s;
  char line[160];
  for (const auto & e : events) {
    std::snprintf(
      line, sizeof(line), "%s%s +%.1f ms: %s %s [%s] vendor %02X %02X %02X %02X %02X %s",
      s.empty() ? "" : "\n  ", joints_[e.joint]->name.c_str(), (e.t - events[0].t) * 1000.0,
      hex(e.code).c_str(), emcy_text(e.code), hex(e.reg, 2).c_str(), e.vendor[0], e.vendor[1],
      e.vendor[2], e.vendor[3], e.vendor[4], vendor_text(e.vendor[0]));
    s += line;
  }
  return s;
}

void Lwa4pSystem::watcher_loop()
{
  while (running_) {
    sleep_ms(20);
    if (!trip_pending_.exchange(false)) {
      continue;
    }
    std::string reason;
    {
      std::lock_guard<std::mutex> lock(trip_mutex_);
      reason = trip_reason_;
    }
    sleep_ms(400);                  // let the other drives report and keep samples after the event
    const std::string faults = describe_faults(trip_time_.load() - 1.0);
    std::vector<std::string> notes = {"fault: " + reason};
    size_t start = 0;
    while (start < faults.size()) {
      const size_t nl = faults.find('\n', start);
      notes.push_back(faults.substr(start, nl == std::string::npos ? nl : nl - start));
      if (nl == std::string::npos) {
        break;
      }
      start = nl + 1;
    }
    const std::string file = recorder_->dump("fault", notes);
    RCLCPP_ERROR(
      logger_, "FAULT: %s -> all drives disabled. Order of emergency messages:\n  %s\n"
      "Last 10 s of all joints: %s\nFix the cause, then call ~/enable again.",
      reason.c_str(), faults.c_str(), file.c_str());
    switch_arm_controller(false);
  }
}

bool Lwa4pSystem::switch_arm_controller(bool activate)
{
  using controller_manager_msgs::srv::SwitchController;
  if (!switch_client_->wait_for_service(std::chrono::seconds(2))) {
    RCLCPP_ERROR(logger_, "%s not available", switch_service_.c_str());
    return false;
  }
  auto req = std::make_shared<SwitchController::Request>();
  (activate ? req->activate_controllers : req->deactivate_controllers).push_back(controller_name_);
  req->strictness = SwitchController::Request::BEST_EFFORT;
  auto future = switch_client_->async_send_request(req);
  if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
    RCLCPP_ERROR(logger_, "switching %s timed out", controller_name_.c_str());
    return false;
  }
  return future.get()->ok;
}

return_type Lwa4pSystem::perform_command_mode_switch(
  const std::vector<std::string> & start, const std::vector<std::string> & stop)
{
  if (!start.empty()) {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    for (auto & j : joints_) {
      j->command = j->position;
      j->cmd_prev = j->position;      // no extrapolation from an old command
      j->cmd_last = j->position;
    }
    follow_ = true;
  }
  if (!stop.empty()) {
    follow_ = false;
  }
  return return_type::OK;
}

uint16_t Lwa4pSystem::status_of(const Joint & j)
{
  std::lock_guard<std::mutex> lock(rx_mutex_);
  return j.status;
}

int32_t Lwa4pSystem::actual_of(const Joint & j)
{
  std::lock_guard<std::mutex> lock(rx_mutex_);
  return j.actual;
}

return_type Lwa4pSystem::read(const rclcpp::Time &, const rclcpp::Duration & period)
{
  const double t = now();
  const double dt = std::max(1e-3, period.seconds());
  for (auto & jp : joints_) {
    auto & j = *jp;
    uint16_t status;
    int16_t current;
    int32_t actual;
    double rx_time;
    bool seen;
    {
      std::lock_guard<std::mutex> lock(rx_mutex_);
      status = j.status;
      current = j.current;
      actual = j.actual;
      rx_time = j.rx_time;
      seen = j.seen;
    }
    j.position = j.sign * actual * kMdegToRad + j.offset;
    j.velocity += kVelocityFilter * ((j.position - j.last_position) / dt - j.velocity);
    j.last_position = j.position;
    j.effort = current;
    // collision / overload: at the current limit for too long
    if (j.mode.load() != Disabled && j.max_current_ma > 0.0 &&
      std::abs(static_cast<double>(current)) >= overload_fraction_ * j.max_current_ma)
    {
      if (j.over_since < 0.0) {
        j.over_since = t;
      } else if (t - j.over_since > overload_trip_s_) {
        trip(j.name + " at its current limit (" + std::to_string(current) + " mA) for " +
          std::to_string(overload_trip_s_) + " s: blocked (collision?) or overloaded");
        j.over_since = -1.0;
      }
    } else {
      j.over_since = -1.0;
    }

    // drive state
    const int mode = j.mode.load();
    if (mode != Disabled) {
      if (status & kSwFault) {
        trip(j.name + " statusword " + hex(status) + " FAULT");
      } else if (mode == Follow && (status & kSwStateMask) != kSwOperationEnabled) {
        trip(j.name + " statusword " + hex(status) + " not enabled any more");
      } else if (seen && t - rx_time > kRxTimeout) {
        trip(j.name + ": no TPDO for " + std::to_string(static_cast<int>(kRxTimeout * 1000)) + " ms");
      }
    }
  }
  return return_type::OK;
}

return_type Lwa4pSystem::write(const rclcpp::Time & time, const rclcpp::Duration &)
{
  if (!sync_thread_) {
    if (cyclic_) {
      std::lock_guard<std::mutex> lock(cycle_mutex_);
      send_cycle(now(), nullptr);
    }
    return return_type::OK;
  }
  // the commands belong to `time`. Its clock depends on the ROS distribution (Humble:
  // system, Jazzy: steady), so only the age is taken from it and put on now(), the clock
  // that cycle_loop() uses
  const double age = (rclcpp::Clock(time.get_clock_type()).now() - time).seconds();
  const double t = now() - age;
  std::lock_guard<std::mutex> lock(cmd_mutex_);
  for (auto & j : joints_) {
    j->cmd_prev = j->cmd_last;
    j->cmd_last = j->command;
  }
  cmd_prev_t_ = cmd_last_t_;
  cmd_last_t_ = t;
  return return_type::OK;
}

// SYNC on a fixed grid. The setpoint for each SYNC is the command line through the
// last two write() calls, evaluated at the SYNC instant (at most 1.5 periods ahead):
// the drives interpolate over a fixed 8 ms, so an irregular SYNC or a setpoint
// sampled at the wrong time becomes a speed jump and a current spike.
void Lwa4pSystem::cycle_loop()
{
  sched_param sp{};
  sp.sched_priority = kCyclePriority;
  if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) {
    RCLCPP_WARN(
      logger_, "CAN cycle thread runs without real-time priority (no permission for SCHED_FIFO); "
      "timing is still from an absolute clock");
  }
  const long period_ns = static_cast<long>(period_ms_) * 1000000L;
  timespec next{};
  clock_gettime(CLOCK_MONOTONIC, &next);
  std::vector<double> commands(joints_.size());
  while (running_) {
    next.tv_nsec += period_ns;
    while (next.tv_nsec >= 1000000000L) {
      next.tv_nsec -= 1000000000L;
      ++next.tv_sec;
    }
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, nullptr);   // absolute: no drift
    timespec woke{};
    clock_gettime(CLOCK_MONOTONIC, &woke);
    double lag = (woke.tv_sec - next.tv_sec) + 1e-9 * (woke.tv_nsec - next.tv_nsec);
    if (lag > 2e-3 * period_ms_) {
      next = woke;                  // fell far behind: restart the grid
      lag = 0.0;
    }
    if (!cyclic_) {
      continue;
    }
    std::lock_guard<std::mutex> cycle_lock(cycle_mutex_);
    if (!cyclic_) {
      continue;                     // stopped while waiting for the lock
    }
    const double t = now();
    // evaluate the command at the grid instant this SYNC belongs to, not at the (possibly
    // late) wake-up: a late SYNC then delays the step instead of making it bigger
    const double t_grid = t - std::max(0.0, lag);
    {
      std::lock_guard<std::mutex> lock(cmd_mutex_);
      const double span = cmd_last_t_ - cmd_prev_t_;
      const double age = t_grid - cmd_last_t_;
      const double ahead = std::clamp(age, 0.0, 1.5e-3 * period_ms_);
      if (follow_ && cmd_prev_t_ > 0.0) {
        if (age > 1.5e-3 * period_ms_) {
          ++stale_;
        }
        if (static_cast<float>(age * 1000.0) > cmd_age_max_.load()) {
          cmd_age_max_ = static_cast<float>(age * 1000.0);
        }
      }
      // linear extrapolation from the last two commands, if they are recent and distinct
      for (size_t i = 0; i < joints_.size(); ++i) {
        const auto & j = *joints_[i];
        double c = j.cmd_last;
        if (std::isfinite(c) && std::isfinite(j.cmd_prev) && span > 1e-4 && span < 0.05) {
          c += (j.cmd_last - j.cmd_prev) / span * ahead;
        }
        commands[i] = c;
      }
    }
    send_cycle(t, &commands);
  }
}

void Lwa4pSystem::send_cycle(double t, const std::vector<double> * commands)
{
  const float dt_ms = static_cast<float>((t - last_cycle_) * 1000.0);
  last_cycle_ = t;
  ++cycles_;
  if (dt_ms > dt_max_.load()) {
    dt_max_ = dt_ms;
  }
  if (dt_ms > 1.5F * static_cast<float>(period_ms_)) {
    ++late_;
  }
  const double max_step = max_step_mdeg_s_ * period_ms_ / 1000.0;   // milli-degrees per cycle

  Sample sample;
  sample.t = t;
  sample.dt_ms = dt_ms;
  for (size_t i = 0; i < joints_.size(); ++i) {
    auto & j = *joints_[i];
    int16_t current;
    int32_t actual;
    uint16_t status;
    {
      std::lock_guard<std::mutex> lock(rx_mutex_);
      actual = j.actual;
      current = j.current;
      status = j.status;
    }
    // set point: measured position (Disabled), hold value or the clamped command (Follow)
    int32_t target = actual;
    const int mode = j.mode.load();
    if (mode == Hold) {
      target = j.hold.load();
    } else if (mode == Follow) {
      target = j.last_target;
      const double command = commands ? (*commands)[i] : j.command;
      if (follow_ && std::isfinite(command)) {
        double wanted = j.sign * (command - j.offset) / kMdegToRad;
        wanted = std::clamp(
          wanted, j.lim_lo + limit_margin_mdeg_, j.lim_hi - limit_margin_mdeg_);
        const double limited = std::clamp(
          wanted, j.last_target - max_step, j.last_target + max_step);
        if (limited != wanted) {
          ++clamped_;
        }
        target = static_cast<int32_t>(std::lround(limited));
      }
      if (std::abs(static_cast<double>(target) - actual) > tracking_limit_mdeg_) {
        trip(j.name + " tracking error " + std::to_string((target - actual) / 1000.0) + " deg");
      }
    }
    j.last_target = target;

    // RPDO 1: controlword (2 bytes), torque offset (2), set point (4)
    CanFrame f;
    f.id = kRpdo1 + j.node;
    f.dlc = 8;
    const uint16_t cw = j.controlword.load();
    const int16_t torque_offset = 0;
    std::memcpy(f.data, &cw, 2);
    std::memcpy(f.data + 2, &torque_offset, 2);
    std::memcpy(f.data + 4, &target, 4);
    if (!bus_->send(f)) {
      ++tx_fail_;
    }
    sample.target[i] = target;
    sample.actual[i] = actual;
    sample.current[i] = current;
    sample.status[i] = status;
  }
  // SYNC: all drives take over their new set point at the same instant
  CanFrame sync;
  sync.id = kSync;
  sync.dlc = 0;
  if (!bus_->send(sync)) {
    ++tx_fail_;
  }
  recorder_->push(sample);
}

bool Lwa4pSystem::wait_status(
  Joint & j, uint16_t mask, uint16_t value, double timeout, std::string & message)
{
  const double t0 = now();
  uint16_t status = 0;
  while (now() - t0 < timeout) {
    status = status_of(j);
    if ((status & mask) == value) {
      return true;
    }
    if (status & kSwFault) {
      break;
    }
    sleep_ms(5);
  }
  message = j.name + ": statusword " + hex(status) + ", wanted mask " + hex(mask) + " = " +
    hex(value);
  return false;
}

bool Lwa4pSystem::enable_joint(Joint & j, std::string & message)
{
  // target pinned to the measured position before the power stage comes up
  const int32_t here = actual_of(j);
  j.hold = here;
  j.last_target = here;
  j.mode = Hold;
  // CiA 402: ready to switch on -> switched on -> operation enabled (brakes open)
  j.controlword = kCwShutdown;
  if (!wait_status(j, kSwStateMask, kSwReadyToSwitchOn, 3.0, message)) {return false;}
  j.controlword = kCwSwitchOn;
  if (!wait_status(j, kSwStateMask, kSwSwitchedOn, 3.0, message)) {return false;}
  j.controlword = kCwEnable;
  if (!wait_status(j, kSwStateMask, kSwOperationEnabled, 10.0, message)) {return false;}
  sleep_ms(static_cast<int>(enable_settle_s_ * 1000.0));

  j.controlword = kCwEnableIp;
  if (!wait_status(j, kSwIpActive, kSwIpActive, 2.0, message)) {
    message += " (interpolation did not start)";
    return false;
  }
  // after a power loss the module searches its commutation; the setpoint stays constant
  const double t0 = now();
  while (true) {
    const auto state = sdo_->read(j.node, kCommutationState, 0);
    if (state & 0x01) {
      break;
    }
    if (status_of(j) & kSwFault) {
      message = j.name + ": fault during commutation search";
      return false;
    }
    if (now() - t0 > kCommutationTimeout) {
      message = j.name + ": commutation search did not finish in " +
        std::to_string(static_cast<int>(kCommutationTimeout)) + " s";
      return false;
    }
    sleep_ms(100);
  }
  if ((status_of(j) & kSwStateMask) != kSwOperationEnabled) {
    message = j.name + ": not enabled after commutation search, statusword " + hex(status_of(j));
    return false;
  }
  RCLCPP_INFO(logger_, "%s enabled, commutation check took %.1f s", j.name.c_str(), now() - t0);
  return true;
}

bool Lwa4pSystem::reset(std::string & message)
{
  nmt_start();
  // the cycle sends these controlwords; a rising edge of bit 7 clears the fault
  for (auto & j : joints_) {
    j->controlword = kCwFaultReset;
  }
  sleep_ms(100);
  for (auto & j : joints_) {
    j->controlword = kCwDisableVoltage;
  }
  sleep_ms(100);
  bool ok = true;
  message.clear();
  for (auto & j : joints_) {
    const uint16_t status = status_of(*j);
    // switch on disabled / ready to switch on / switched on: all can be enabled from
    const bool ready = !(status & kSwFault) &&
      ((status & kSwDisabledMask) == kSwSwitchOnDisabled ||
      (status & kSwStateMask) == kSwReadyToSwitchOn || (status & kSwStateMask) == kSwSwitchedOn);
    ok = ok && ready;
    message += j->name + ": " + hex(status) + (ready ? " ready; " : " NOT READY; ");
  }
  return ok;
}

bool Lwa4pSystem::enable(std::string & message)
{
  std::lock_guard<std::mutex> lock(enable_mutex_);
  if (enabled_) {
    message = "already enabled";
    return true;
  }
  if (!cyclic_) {
    message = "hardware interface is not active";
    return false;
  }
  tripped_ = false;
  trip_pending_ = false;
  std::string detail;
  if (!reset(detail)) {
    message = "not ready (motor power? E-stop?): " + detail;
    RCLCPP_ERROR(logger_, "%s", message.c_str());
    return false;
  }
  try {
    for (auto & j : joints_) {
      sdo_->write(j->node, kModesOfOperation, 0, static_cast<uint8_t>(kModeInterpolatedPosition), 1);
      if (static_cast<int8_t>(sdo_->read(j->node, kModesOfOperationDisplay, 0)) !=
        kModeInterpolatedPosition)
      {
        throw std::runtime_error(j->name + " did not switch to Interpolated Position mode");
      }
    }
    // one joint at a time, the brakes and the commutation search draw a current peak
    for (auto & j : joints_) {
      if (!enable_joint(*j, message) || tripped_) {
        throw std::runtime_error(message.empty() ? "tripped during enable" : message);
      }
    }
  } catch (const std::exception & e) {
    message = std::string("enable failed: ") + e.what();
    RCLCPP_ERROR(logger_, "%s", message.c_str());
    disable();
    return false;
  }
  for (auto & j : joints_) {
    j->mode = Follow;
  }
  enabled_ = true;
  if (!switch_arm_controller(true)) {
    message = "drives enabled, but " + controller_name_ + " could not be activated";
    RCLCPP_ERROR(logger_, "%s", message.c_str());
    disable();
    return false;
  }
  message = "all joints enabled, holding position (Interpolated Position mode)";
  return true;
}

void Lwa4pSystem::disable(bool stop_controller)
{
  if (stop_controller) {
    switch_arm_controller(false);
  }
  enabled_ = false;
  for (auto & j : joints_) {
    j->hold = j->last_target;
    j->mode = Hold;                 // leaving "operation enabled" is intended from here on
  }
  // ramp down through "switched on" so the brakes close before the power stage is off
  for (uint16_t cw : {kCwSwitchOn, kCwShutdown}) {
    for (auto & j : joints_) {
      j->controlword = cw;
    }
    sleep_ms(50);
  }
  for (auto & j : joints_) {
    j->mode = Disabled;
  }
}

}  // namespace lwa4p_canopen

PLUGINLIB_EXPORT_CLASS(lwa4p_canopen::Lwa4pSystem, hardware_interface::SystemInterface)
