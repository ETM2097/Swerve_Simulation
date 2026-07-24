#include "hoverboard_hardware/hoverboard_system.hpp"

#include <cmath>
#include <limits>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace hoverboard_hardware
{


// Helper: read an optional int param, return default_val if absent

static int get_int_param(
  const hardware_interface::HardwareInfo & info,
  const std::string & key,
  int default_val)
{
  if (info.hardware_parameters.count(key)) {
    return std::stoi(info.hardware_parameters.at(key));
  }
  return default_val;
}


// on_init

hardware_interface::CallbackReturn HoverboardSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) !=
      hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Required parameters
  cfg_.device_front   = info_.hardware_parameters.at("device_front");
  cfg_.device_rear    = info_.hardware_parameters.at("device_rear");
  cfg_.fl_wheel_name  = info_.hardware_parameters.at("fl_wheel_name");
  cfg_.fr_wheel_name  = info_.hardware_parameters.at("fr_wheel_name");
  cfg_.rl_wheel_name  = info_.hardware_parameters.at("rl_wheel_name");
  cfg_.rr_wheel_name  = info_.hardware_parameters.at("rr_wheel_name");

  // Optional parameters
  cfg_.baud_rate   = get_int_param(info_, "baud_rate",   115200);
  cfg_.speed_scale =
    info_.hardware_parameters.count("speed_scale")
    ? std::stod(info_.hardware_parameters.at("speed_scale"))
    : 19.1;

  cfg_.fl_sign = get_int_param(info_, "fl_sign", 1);
  cfg_.fr_sign = get_int_param(info_, "fr_sign", 1);
  cfg_.rl_sign = get_int_param(info_, "rl_sign", 1);
  cfg_.rr_sign = get_int_param(info_, "rr_sign", 1);

  // enc_sign defaults to the corresponding cmd sign if not explicitly set.
  // For the hoverboard board the right motor's hall counter runs opposite to the ros2_control
  // set fr_enc_sign=-1, rr_enc_sign=-1.
  cfg_.fl_enc_sign = get_int_param(info_, "fl_enc_sign", cfg_.fl_sign);
  cfg_.fr_enc_sign = get_int_param(info_, "fr_enc_sign", cfg_.fr_sign);
  cfg_.rl_enc_sign = get_int_param(info_, "rl_enc_sign", cfg_.rl_sign);
  cfg_.rr_enc_sign = get_int_param(info_, "rr_enc_sign", cfg_.rr_sign);

  // Hall ticks per revolution
  hall_ticks_per_rev_ =
    info_.hardware_parameters.count("hall_ticks_per_rev")
    ? std::stod(info_.hardware_parameters.at("hall_ticks_per_rev"))
    : kDefaultHallTicksPerRev;

  wheel_fl_.setup(cfg_.fl_wheel_name, cfg_.fl_sign, cfg_.fl_enc_sign);
  wheel_fr_.setup(cfg_.fr_wheel_name, cfg_.fr_sign, cfg_.fr_enc_sign);
  wheel_rl_.setup(cfg_.rl_wheel_name, cfg_.rl_sign, cfg_.rl_enc_sign);
  wheel_rr_.setup(cfg_.rr_wheel_name, cfg_.rr_sign, cfg_.rr_enc_sign);

  // Validate joint interfaces (1 command velocity, 2 states: position + velocity)
  for (const auto & joint : info_.joints) {
    if (joint.command_interfaces.size() != 1 ||
        joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_FATAL(get_logger(),
        "Joint '%s': expected 1 velocity command interface, got %zu.",
        joint.name.c_str(), joint.command_interfaces.size());
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (joint.state_interfaces.size() != 2 ||
        joint.state_interfaces[0].name != hardware_interface::HW_IF_POSITION ||
        joint.state_interfaces[1].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_FATAL(get_logger(),
        "Joint '%s': expected [position, velocity] state interfaces.", joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  RCLCPP_INFO(get_logger(),
    "HoverboardSystem initialised: front=%s rear=%s baud=%d scale=%.2f ticks/rev=%.1f",
    cfg_.device_front.c_str(), cfg_.device_rear.c_str(),
    cfg_.baud_rate, cfg_.speed_scale, hall_ticks_per_rev_);

  return hardware_interface::CallbackReturn::SUCCESS;
}


// export_state_interfaces
std::vector<hardware_interface::StateInterface>
HoverboardSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> si;

  si.emplace_back(wheel_fl_.name, hardware_interface::HW_IF_POSITION, &wheel_fl_.pos);
  si.emplace_back(wheel_fl_.name, hardware_interface::HW_IF_VELOCITY, &wheel_fl_.vel);

  si.emplace_back(wheel_fr_.name, hardware_interface::HW_IF_POSITION, &wheel_fr_.pos);
  si.emplace_back(wheel_fr_.name, hardware_interface::HW_IF_VELOCITY, &wheel_fr_.vel);

  si.emplace_back(wheel_rl_.name, hardware_interface::HW_IF_POSITION, &wheel_rl_.pos);
  si.emplace_back(wheel_rl_.name, hardware_interface::HW_IF_VELOCITY, &wheel_rl_.vel);

  si.emplace_back(wheel_rr_.name, hardware_interface::HW_IF_POSITION, &wheel_rr_.pos);
  si.emplace_back(wheel_rr_.name, hardware_interface::HW_IF_VELOCITY, &wheel_rr_.vel);

  return si;
}


// export_command_interfaces
std::vector<hardware_interface::CommandInterface>
HoverboardSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> ci;

  ci.emplace_back(wheel_fl_.name, hardware_interface::HW_IF_VELOCITY, &wheel_fl_.cmd);
  ci.emplace_back(wheel_fr_.name, hardware_interface::HW_IF_VELOCITY, &wheel_fr_.cmd);
  ci.emplace_back(wheel_rl_.name, hardware_interface::HW_IF_VELOCITY, &wheel_rl_.cmd);
  ci.emplace_back(wheel_rr_.name, hardware_interface::HW_IF_VELOCITY, &wheel_rr_.cmd);

  return ci;
}


// on_configure: open serial ports
hardware_interface::CallbackReturn HoverboardSystem::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(get_logger(), "Configuring HoverboardSystem …");

  if (board_front_.connected()) board_front_.disconnect();
  if (board_rear_.connected())  board_rear_.disconnect();

  bool ok_front = board_front_.connect(cfg_.device_front, cfg_.baud_rate, get_logger());
  bool ok_rear  = board_rear_.connect(cfg_.device_rear,  cfg_.baud_rate, get_logger());

  if (!ok_front || !ok_rear) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(get_logger(), "HoverboardSystem configured.");
  return hardware_interface::CallbackReturn::SUCCESS;
}


// on_activate: reset wheel states to zero, clear hall tracking, ensure serial ports are connected
hardware_interface::CallbackReturn HoverboardSystem::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(get_logger(), "Activating HoverboardSystem …");

  if (!board_front_.connected()) {
    board_front_.connect(cfg_.device_front, cfg_.baud_rate, get_logger());
  }
  if (!board_rear_.connected()) {
    board_rear_.connect(cfg_.device_rear, cfg_.baud_rate, get_logger());
  }

  // Reset wheel positions and hall tracking on activation
  wheel_fl_.pos = wheel_fr_.pos = wheel_rl_.pos = wheel_rr_.pos = 0.0;
  wheel_fl_.vel = wheel_fr_.vel = wheel_rl_.vel = wheel_rr_.vel = 0.0;
  wheel_fl_.cmd = wheel_fr_.cmd = wheel_rl_.cmd = wheel_rr_.cmd = 0.0;
  hall_initialized_ = false;

  RCLCPP_INFO(get_logger(), "HoverboardSystem active.");
  return hardware_interface::CallbackReturn::SUCCESS;
}


// on_deactivate: disconnect serial ports
hardware_interface::CallbackReturn HoverboardSystem::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(get_logger(), "Deactivating HoverboardSystem …");
  board_front_.disconnect();
  board_rear_.disconnect();
  RCLCPP_INFO(get_logger(), "HoverboardSystem deactivated.");
  return hardware_interface::CallbackReturn::SUCCESS;
}


// read() - drain serial buffers, parse EFeru feedback, update wheel states
hardware_interface::return_type HoverboardSystem::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  if (!board_front_.connected() || !board_rear_.connected()) {
    return hardware_interface::return_type::ERROR;
  }

  const double dt = period.seconds();
  const double ticks_to_rad = (2.0 * M_PI) / hall_ticks_per_rev_;

  // Front board (FL=left, FR=right)
  SerialFeedback fb_front;
  if (board_front_.read_feedback(fb_front)) {
    if (!hall_initialized_) {
      // Seed previous values on the first valid frame so first delta is zero
      prev_hall_front_L_ = fb_front.hallPosL;
      prev_hall_front_R_ = fb_front.hallPosR;
      prev_hall_rear_L_  = fb_front.hallPosL;  // will be overwritten by rear read below
      prev_hall_rear_R_  = fb_front.hallPosR;
    }

    // Compute hall tick deltas, update previous values for next time. Cast to signed to handle wrap-around correctly.
    const int16_t delta_fl = static_cast<int16_t>(fb_front.hallPosL - prev_hall_front_L_);
    const int16_t delta_fr = static_cast<int16_t>(fb_front.hallPosR - prev_hall_front_R_);
    prev_hall_front_L_ = fb_front.hallPosL;
    prev_hall_front_R_ = fb_front.hallPosR;

    // Position: accumulate directly from hall ticks (no drift)
    wheel_fl_.pos += delta_fl * ticks_to_rad * wheel_fl_.enc_sign;
    wheel_fr_.pos += delta_fr * ticks_to_rad * wheel_fr_.enc_sign;

    // Velocity: ticks over this period → rad/s (guard against dt=0)
    if (dt > 0.0) {
      wheel_fl_.vel = delta_fl * ticks_to_rad * wheel_fl_.enc_sign / dt;
      wheel_fr_.vel = delta_fr * ticks_to_rad * wheel_fr_.enc_sign / dt;
    }
  }

  // Rear board (RL=left, RR=right)
  SerialFeedback fb_rear;
  if (board_rear_.read_feedback(fb_rear)) {
    if (!hall_initialized_) {
      prev_hall_rear_L_ = fb_rear.hallPosL;
      prev_hall_rear_R_ = fb_rear.hallPosR;
      hall_initialized_ = true;
    }

    const int16_t delta_rl = static_cast<int16_t>(fb_rear.hallPosL - prev_hall_rear_L_);
    const int16_t delta_rr = static_cast<int16_t>(fb_rear.hallPosR - prev_hall_rear_R_);
    prev_hall_rear_L_ = fb_rear.hallPosL;
    prev_hall_rear_R_ = fb_rear.hallPosR;

    wheel_rl_.pos += delta_rl * ticks_to_rad * wheel_rl_.enc_sign;
    wheel_rr_.pos += delta_rr * ticks_to_rad * wheel_rr_.enc_sign;

    if (dt > 0.0) {
      wheel_rl_.vel = delta_rl * ticks_to_rad * wheel_rl_.enc_sign / dt;
      wheel_rr_.vel = delta_rr * ticks_to_rad * wheel_rr_.enc_sign / dt;
    }
  }

  return hardware_interface::return_type::OK;
}


// write() - convert wheel velocity commands to EFeru units and send
hardware_interface::return_type HoverboardSystem::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!board_front_.connected() || !board_rear_.connected()) {
    return hardware_interface::return_type::ERROR;
  }

  // Convert rad/s -> EFeru units, apply cmd_sign correction, clamp to [-1000, 1000]
  auto to_eferu = [&](const HoverWheel & w) -> int16_t {
    double scaled = w.cmd * w.cmd_sign * cfg_.speed_scale;
    if (scaled >  1000.0) scaled =  1000.0;
    if (scaled < -1000.0) scaled = -1000.0;
    return static_cast<int16_t>(scaled);
  };

  // send_command(left_cmd, right_cmd) performs steer/speed de-mixing internally in the EFeru firmware
  board_front_.send_command(to_eferu(wheel_fl_), to_eferu(wheel_fr_));
  board_rear_.send_command( to_eferu(wheel_rl_), to_eferu(wheel_rr_));

  return hardware_interface::return_type::OK;
}

}  // namespace hoverboard_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  hoverboard_hardware::HoverboardSystem, hardware_interface::SystemInterface)
