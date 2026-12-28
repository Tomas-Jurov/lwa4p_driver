/**
 * @file canopen.hpp
 * @brief CANopen (CiA 301) and drive profile (CiA 402) constants used by the driver.
 *
 * Quick reference for the LWA 4P:
 * - Every joint is one SCHUNK ERB module, a CANopen node (IDs 3..8 on the
 *   arm). Positions are in milli-degrees.
 * - Messages are identified by a COB-ID = function base + node ID, e.g. the
 *   first receive PDO of node 4 is 0x200 + 4 = 0x204.
 * - The drive follows the CiA 402 state machine: it is switched on step by
 *   step with the *controlword* and reports its state in the *statusword*.
 */

#ifndef LWA4P_CANOPEN_DRIVER__CANOPEN_HPP_
#define LWA4P_CANOPEN_DRIVER__CANOPEN_HPP_

#include <cstdint>

namespace lwa4p_canopen
{
/// CANopen protocol constants.
namespace canopen
{

/// @name COB-IDs (function code bases; add the node ID where noted)
/// @{
constexpr uint32_t kNmt = 0x000;        ///< Network management (broadcast).
constexpr uint32_t kSync = 0x080;       ///< SYNC: all drives latch their set point at once.
constexpr uint32_t kEmcy = 0x080;       ///< + node: emergency (fault) message.
constexpr uint32_t kTpdo1 = 0x180;      ///< + node: drive -> PC (statusword, current, position).
constexpr uint32_t kRpdo1 = 0x200;      ///< + node: PC -> drive (controlword, torque offset, set point).
constexpr uint32_t kSdoResponse = 0x580;  ///< + node: SDO reply from the drive.
constexpr uint32_t kSdoRequest = 0x600;   ///< + node: SDO request to the drive.
/// @}

/// NMT command "start remote node" (enter the operational state; PDOs start).
constexpr uint8_t kNmtStart = 0x01;

/// @name SDO command specifiers (byte 0 of an SDO frame)
/// @{
constexpr uint8_t kSdoUpload = 0x40;        ///< Read request.
constexpr uint8_t kSdoDownload1 = 0x2F;     ///< Write request, 1 data byte.
constexpr uint8_t kSdoDownload2 = 0x2B;     ///< Write request, 2 data bytes.
constexpr uint8_t kSdoDownload4 = 0x23;     ///< Write request, 4 data bytes.
constexpr uint8_t kSdoAbort = 0x80;         ///< Abort; bytes 4..7 hold the abort code.
/// @}

/// @name Object dictionary entries used by the driver
/// @{
constexpr uint16_t kRpdo1Mapping = 0x1600;      ///< Mapping of RPDO 1.
constexpr uint16_t kTpdo1Mapping = 0x1A00;      ///< Mapping of TPDO 1.
constexpr uint16_t kCommutationState = 0x2050;  ///< SCHUNK: bit 0 = commutation found.
constexpr uint16_t kControlword = 0x6040;
constexpr uint16_t kStatusword = 0x6041;
constexpr uint16_t kModesOfOperation = 0x6060;
constexpr uint16_t kModesOfOperationDisplay = 0x6061;
constexpr uint16_t kPositionActual = 0x6064;    ///< Milli-degrees.
constexpr uint16_t kMaxCurrent = 0x6073;        ///< Per mille of the rated current.
constexpr uint16_t kMotorRatedCurrent = 0x6075; ///< mA.
constexpr uint16_t kCurrentActual = 0x6077;
constexpr uint16_t kSoftwarePositionLimit = 0x607D;  ///< Sub 1 = min, sub 2 = max.
constexpr uint16_t kInterpolationTimePeriod = 0x60C2;  ///< Sub 1 = value, sub 2 = exponent.
/// @}

/// Mode of operation "Interpolated Position" (CiA 402).
constexpr int8_t kModeInterpolatedPosition = 7;

/// @name Controlword values (CiA 402 state machine commands)
/// @{
constexpr uint16_t kCwDisableVoltage = 0x0000;  ///< -> "switch on disabled".
constexpr uint16_t kCwShutdown = 0x0006;        ///< -> "ready to switch on" (brakes closed).
constexpr uint16_t kCwSwitchOn = 0x0007;        ///< -> "switched on".
constexpr uint16_t kCwEnable = 0x000F;          ///< -> "operation enabled" (brakes open).
constexpr uint16_t kCwEnableIp = 0x001F;        ///< Enabled + bit 4: interpolation active.
constexpr uint16_t kCwFaultReset = 0x0080;      ///< Rising edge of bit 7 clears a fault.
/// @}

/// @name Statusword bits, masks and states
/// @{
constexpr uint16_t kSwFault = 0x0008;           ///< Bit 3: fault.
constexpr uint16_t kSwIpActive = 0x1000;        ///< Bit 12: interpolation running.
constexpr uint16_t kSwStateMask = 0x006F;       ///< Bits that identify the state.
constexpr uint16_t kSwReadyToSwitchOn = 0x0021;
constexpr uint16_t kSwSwitchedOn = 0x0023;
constexpr uint16_t kSwOperationEnabled = 0x0027;
constexpr uint16_t kSwDisabledMask = 0x004F;    ///< "Switch on disabled" ignores bit 5.
constexpr uint16_t kSwSwitchOnDisabled = 0x0040;
/// @}

/// @name SCHUNK factory PDO mapping (entry = index << 16 | sub << 8 | bits)
/// @{
constexpr uint32_t kRpdo1Map[3] = {0x60400010, 0x60B20010, 0x60C10120};  ///< cw, torque offset, IP set point.
constexpr uint32_t kTpdo1Map[3] = {0x60410010, 0x60770010, 0x60640020};  ///< sw, current, position.
/// @}

/// @name EMCY error codes the driver explains in its log
/// @{
constexpr uint16_t kEmcyUndervoltage = 0x3222;  ///< DC link undervoltage (supply sagged).
constexpr uint16_t kEmcyCommutation = 0x7122;
constexpr uint16_t kEmcyFollowingError = 0x8611;
constexpr uint16_t kEmcyHeartbeat = 0x8130;
constexpr uint16_t kEmcyBusOff = 0x8140;
/// @}

}  // namespace canopen
}  // namespace lwa4p_canopen

#endif  // LWA4P_CANOPEN_DRIVER__CANOPEN_HPP_
