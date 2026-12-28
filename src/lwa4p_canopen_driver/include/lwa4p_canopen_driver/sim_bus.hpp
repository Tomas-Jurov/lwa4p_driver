/**
 * @file sim_bus.hpp
 * @brief Software model of the SCHUNK ERB drive modules, for testing without hardware.
 */

#ifndef LWA4P_CANOPEN_DRIVER__SIM_BUS_HPP_
#define LWA4P_CANOPEN_DRIVER__SIM_BUS_HPP_

#include <condition_variable>
#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <utility>
#include <vector>

#include "lwa4p_canopen_driver/can_bus.hpp"

namespace lwa4p_canopen
{

/**
 * @brief Simulated CAN bus with one simulated drive per node.
 *
 * Reproduces the behaviour measured on the real arm, so the driver's
 * start-up and enable sequence can be tested on any PC:
 * - drives start in "not ready" (latched undervoltage after power-up) and
 *   need a fault reset,
 * - the SCHUNK factory PDO mapping and positions in milli-degrees,
 * - a commutation search on the first enable (about 0.4 s),
 * - a simple first-order position response to the set point on every SYNC.
 *
 * Fault injection: the environment variable `LWA4P_SIM_FAULT="node:seconds"`
 * makes that node report undervoltage (EMCY 0x3222) that many seconds after
 * it was enabled.
 */
class SimBus : public CanBus
{
public:
  /// @param nodes CANopen node IDs to simulate.
  explicit SimBus(const std::vector<uint8_t> & nodes);

  /// Handle a frame as the drives would (NMT, SYNC, RPDO or SDO request).
  bool send(const CanFrame & frame) override;
  /// Return the next frame the simulated drives produced.
  bool receive(CanFrame & frame, int timeout_ms) override;

private:
  /// State of one simulated drive.
  struct Drive
  {
    uint8_t id{0};                    ///< Node ID.
    bool operational{false};          ///< NMT state: PDOs only flow when operational.
    /// Simplified CiA 402 state machine.
    enum class State {NotReady, Disabled, Ready, SwitchedOn, Enabled, Fault} state{State::NotReady};
    uint16_t cw{0};                   ///< Last controlword received.
    int32_t target{0};                ///< Last set point received (milli-degrees).
    int32_t position{0};              ///< Simulated position (milli-degrees).
    uint16_t max_current{2671};       ///< Object 0x6073 (per mille of rated current).
    int mode{0};                      ///< Mode of operation (0x6060).
    bool commutated{false};           ///< Commutation search finished.
    int commutation_ticks{0};         ///< SYNC cycles spent in the commutation search.
    int enabled_ticks{0};             ///< SYNC cycles since entering "operation enabled".
    /// CiA 402 statusword for the current state.
    uint16_t status() const;
  };

  void on_sdo(Drive & d, const CanFrame & f);   ///< Answer an SDO request.
  void on_sync();                               ///< Advance all drives by one cycle, send TPDOs.
  void apply_controlword(Drive & d);            ///< State machine transition.
  void push(const CanFrame & f);                ///< Queue a frame for receive().

  std::map<uint8_t, Drive> drives_;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<CanFrame> rx_;     ///< Frames waiting to be received by the driver.
  int fault_node_{-1};          ///< Node that will fault (-1 = none), from LWA4P_SIM_FAULT.
  int fault_ticks_{0};          ///< Cycles after enable until that node faults.
};

}  // namespace lwa4p_canopen

#endif  // LWA4P_CANOPEN_DRIVER__SIM_BUS_HPP_
