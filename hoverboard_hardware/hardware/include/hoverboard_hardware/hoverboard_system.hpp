#ifndef HOVERBOARD_HARDWARE__HOVERBOARD_SYSTEM_HPP_
#define HOVERBOARD_HARDWARE__HOVERBOARD_SYSTEM_HPP_

#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "hoverboard_hardware/visibility_control.h"
#include "hoverboard_hardware/hoverboard_comms.hpp"

namespace hoverboard_hardware
{

// ---------------------------------------------------------------------------
// Lightweight wheel state/command holder
// ---------------------------------------------------------------------------
struct HoverWheel
{
  std::string name;
  double cmd = 0.0;  // commanded velocity [rad/s]
  double vel = 0.0;  // measured  velocity [rad/s]
  double pos = 0.0;  // integrated position [rad]
  int    cmd_sign = 1;  // +1/-1: applied to velocity command → EFeru units (write path)
  int    enc_sign = 1;  // +1/-1: applied to hall tick delta → rad (read path)
                        // On hoverboards the right motor's hall counter runs opposite
                        // to the ros2_control joint convention, so set enc_sign=-1 for
                        // right-side wheels while keeping cmd_sign=+1.

  void setup(const std::string & wheel_name, int polarity_cmd_sign, int polarity_enc_sign)
  {
    name     = wheel_name;
    cmd_sign = (polarity_cmd_sign >= 0) ? 1 : -1;
    enc_sign = (polarity_enc_sign >= 0) ? 1 : -1;
  }
};

// ---------------------------------------------------------------------------
// HoverboardSystem  -  ros2_control SystemInterface
//
// Controls 4 wheels via 2 EFeru hoverboard controllers:
//   Board 0 (front): front_left (L) + front_right (R)
//   Board 1 (rear) : rear_left  (L) + rear_right  (R)
//
// URDF parameters (all inside the <hardware> block):
//
//   Required:
//     device_front      /dev/hoverboard_front    serial port for front board
//     device_rear       /dev/hoverboard_rear     serial port for rear  board
//     fl/fr/rl/rr_wheel_name                     matching URDF joint names
//
//   Optional and subject to change:
//     baud_rate         115200                   UART baud rate
//     speed_scale       19.1                     rad/s -> EFeru units [-1000,1000]
//     hall_ticks_per_rev 90                      ticks per mechanical revolution
//
//   Command polarity (write path - applied before send_command):
//     fl_sign / fr_sign / rl_sign / rr_sign      default +1
//     Keep +1 for all on a standard hoverboard.  send_command() already
//     handles the physical motor mirroring.  Set -1 only for a motor
//     whose wiring is physically reversed.
//
//   Encoder polarity (read path - applied to hall tick deltas):
//     fl_enc_sign / fr_enc_sign / rl_enc_sign / rr_enc_sign
//     Defaults to the corresponding *_sign value if not set.
//     On hoverboards the right motor's hall counter runs opposite to the
//     ros2_control joint convention (mirrored motor mounting), so:
//       fl_enc_sign = +1,  fr_enc_sign = -1
//       rl_enc_sign = +1,  rr_enc_sign = -1
//     These two signs MUST be separate — setting fr_sign=-1 would also
//     invert the command, causing the robot to spin instead of going straight.
//
// See README.md for a full parameter reference and the motor-mirroring explanation.
// ---------------------------------------------------------------------------
class HoverboardSystem : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(HoverboardSystem)

  HOVERBOARD_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  HOVERBOARD_HARDWARE_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  HOVERBOARD_HARDWARE_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  HOVERBOARD_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  HOVERBOARD_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  HOVERBOARD_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  HOVERBOARD_HARDWARE_PUBLIC
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  HOVERBOARD_HARDWARE_PUBLIC
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct Config
  {
    std::string device_front;
    std::string device_rear;
    int    baud_rate   = 115200;
    double speed_scale = 19.1;   // rad/s → EFeru units

    std::string fl_wheel_name;
    std::string fr_wheel_name;
    std::string rl_wheel_name;
    std::string rr_wheel_name;

    int fl_sign = 1;      // command polarity
    int fr_sign = 1;
    int rl_sign = 1;
    int rr_sign = 1;
    int fl_enc_sign = 1;  // encoder/hall polarity (defaults to same as cmd sign)
    int fr_enc_sign = 1;
    int rl_enc_sign = 1;
    int rr_enc_sign = 1;
  };

  // Typical hoverboard motor: 15 pole pairs → 6 hall states × 15 = 90 ticks/mechanical rev.
  // Adjust via the 'hall_ticks_per_rev' URDF parameter if your motor differs.
  static constexpr double kDefaultHallTicksPerRev = 90.0;

  Config        cfg_;
  HoverboardComms board_front_;  // Board 0: FL (left) + FR (right)
  HoverboardComms board_rear_;   // Board 1: RL (left) + RR (right)
  HoverWheel    wheel_fl_, wheel_fr_, wheel_rl_, wheel_rr_;

  // Previous hall tick readings for delta computation (int16_t arithmetic handles wrap-around)
  int16_t prev_hall_front_L_{0};
  int16_t prev_hall_front_R_{0};
  int16_t prev_hall_rear_L_{0};
  int16_t prev_hall_rear_R_{0};
  bool    hall_initialized_{false};

  double hall_ticks_per_rev_{kDefaultHallTicksPerRev};
};

}  // namespace hoverboard_hardware

#endif  // HOVERBOARD_HARDWARE__HOVERBOARD_SYSTEM_HPP_
