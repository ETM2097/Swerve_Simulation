#ifndef FEETECH_HARDWARE__FEETECH_SYSTEM_HPP_
#define FEETECH_HARDWARE__FEETECH_SYSTEM_HPP_

#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "feetech_hardware/visibility_control.h"
#include "feetech_hardware/sts_comms.hpp"

namespace feetech_hardware
{

// One steering servo joint
struct SteerJoint
{
  std::string name;
  uint8_t  servo_id       = 1;
  int      bus_index       = 0;      // 0 = front, 1 = rear
  double   cmd_rad         = 0.0;    // commanded position [rad]
  double   pos_rad         = 0.0;    // measured  position [rad]
  double   vel_rad         = 0.0;    // estimated velocity [rad/s] (from Δpos/Δt)
  double   offset_rad      = 0.0;    // mechanical offset [rad]
  int      sign            = 1;      // +1 or -1

  uint16_t rad_to_counts(double rad, double counts_per_rad, uint16_t center) const
  {
    double corrected = rad * sign + offset_rad;
    int raw = static_cast<int>(center + corrected * counts_per_rad);
    if (raw < STS_POS_MIN) raw = STS_POS_MIN;
    if (raw > STS_POS_MAX) raw = STS_POS_MAX;
    return static_cast<uint16_t>(raw);
  }

  double counts_to_rad(int counts, double counts_per_rad, uint16_t center) const
  {
    return (static_cast<double>(counts - center) / counts_per_rad - offset_rad) * sign;
  }

  // Convert raw STS speed register value to rad/s (handles sign bit + mount polarity)
  double speed_counts_to_rad(int raw_speed, double counts_per_rad) const
  {
    int magnitude = raw_speed & 0x7FFF;
    int dir = (raw_speed & 0x8000) ? -1 : 1;
    return dir * sign * static_cast<double>(magnitude) / counts_per_rad;
  }
};

// FeetechSystem (servo producer) — ros2_control SystemInterface
//
// Controls 4 steering servos via 2 STS serial buses:
//   Bus 0 (front): fl_steer + fr_steer
//   Bus 1 (rear) : rl_steer + rr_steer
//
// Each joint exposes: command position + state position + state velocity.
//
// URDF parameters:
//   device_front / device_rear   — serial port paths
//   baud_rate                    — default 1000000
//   center_position              — servo counts at 0° (default 2048)
//   counts_per_radian            — counts per radian (default 651.9 aprox 4096/2π)
//   min_angle / max_angle        — steering limits in rad (default +-π/2)
//   fl_steer_name / fl_steer_id  — joint name and servo ID per wheel
//   fl_steer_offset              — mechanical offset per wheel [rad] if the zero position does not correspond to the center
//   fl_steer_sign                — polarity per wheel (1 or -1 depending on the orientation)

class FeetechSystem : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(FeetechSystem)

  FEETECH_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  FEETECH_HARDWARE_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  FEETECH_HARDWARE_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  FEETECH_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  FEETECH_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  FEETECH_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  FEETECH_HARDWARE_PUBLIC
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  FEETECH_HARDWARE_PUBLIC
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct Config
  {
    std::string device_front;
    std::string device_rear;
    int      baud_rate         = 1000000;
    uint16_t center_position   = STS_POS_CENTER;
    double   counts_per_radian = 4096.0 / (2.0 * M_PI);  // 651.9
    double   min_angle         = -M_PI / 2.0;             // -90°
    double   max_angle         =  M_PI / 2.0;             // +90°
    uint16_t servo_speed       = 2400;                    // steps/sec for goal positioning
    uint8_t  servo_acceleration = 50;                     // acceleration register value
  };

  Config     cfg_;
  StsComms   bus_[2];  // 0 = front, 1 = rear
  SteerJoint joints_[4];  // FL, FR, RL, RR
};

}  // namespace feetech_hardware

#endif  // FEETECH_HARDWARE__FEETECH_SYSTEM_HPP_
