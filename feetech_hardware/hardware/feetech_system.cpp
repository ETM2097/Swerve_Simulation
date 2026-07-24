#include "feetech_hardware/feetech_system.hpp"

#include <cmath>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace feetech_hardware
{

// helpers
static int get_int(const hardware_interface::HardwareInfo & info,
                   const std::string & key, int def)
{
  auto it = info.hardware_parameters.find(key);
  return it != info.hardware_parameters.end() ? std::stoi(it->second) : def;
}

static double get_dbl(const hardware_interface::HardwareInfo & info,
                      const std::string & key, double def)
{
  auto it = info.hardware_parameters.find(key);
  return it != info.hardware_parameters.end() ? std::stod(it->second) : def;
}

static std::string get_str(const hardware_interface::HardwareInfo & info,
                           const std::string & key, const std::string & def = "")
{
  auto it = info.hardware_parameters.find(key);
  return it != info.hardware_parameters.end() ? it->second : def;
}

// on_init

hardware_interface::CallbackReturn FeetechSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) !=
      hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  cfg_.device_front     = info_.hardware_parameters.at("device_front");
  cfg_.device_rear      = info_.hardware_parameters.at("device_rear");
  cfg_.baud_rate        = get_int(info_, "baud_rate", 1000000);
  cfg_.center_position  = static_cast<uint16_t>(get_int(info_, "center_position", STS_POS_CENTER));
  cfg_.counts_per_radian = get_dbl(info_, "counts_per_radian", 4096.0 / (2.0 * M_PI));
  cfg_.min_angle        = get_dbl(info_, "min_angle", -M_PI / 2.0);
  cfg_.max_angle        = get_dbl(info_, "max_angle",  M_PI / 2.0);
  cfg_.servo_speed      = static_cast<uint16_t>(get_int(info_, "servo_speed", 2400));
  cfg_.servo_acceleration = static_cast<uint8_t>(get_int(info_, "servo_acceleration", 50));

  // Joint configuration: FL=0, FR=1, RL=2, RR=3
  struct JointDef {
    const char * name_key;
    const char * id_key;
    const char * offset_key;
    const char * sign_key;
    int bus;
  };
  const JointDef defs[4] = {
    {"fl_steer_name", "fl_steer_id", "fl_steer_offset", "fl_steer_sign", 0},
    {"fr_steer_name", "fr_steer_id", "fr_steer_offset", "fr_steer_sign", 0},
    {"rl_steer_name", "rl_steer_id", "rl_steer_offset", "rl_steer_sign", 1},
    {"rr_steer_name", "rr_steer_id", "rr_steer_offset", "rr_steer_sign", 1},
  };

  const char * default_names[] = {
    "fl_steer_joint", "fr_steer_joint", "rl_steer_joint", "rr_steer_joint"
  };

  for (int i = 0; i < 4; ++i) {
    joints_[i].name       = get_str(info_, defs[i].name_key, default_names[i]);
    joints_[i].servo_id   = static_cast<uint8_t>(get_int(info_, defs[i].id_key, (i % 2) + 1));
    joints_[i].offset_rad = get_dbl(info_, defs[i].offset_key, 0.0);
    joints_[i].sign       = get_int(info_, defs[i].sign_key, 1) >= 0 ? 1 : -1;
    joints_[i].bus_index  = defs[i].bus;
  }

  // Validate joint interfaces (1 command position, 2 states: position + velocity)
  for (const auto & joint : info_.joints) {
    if (joint.command_interfaces.size() != 1 ||
        joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION)
    {
      RCLCPP_FATAL(get_logger(),
        "Joint '%s': expected 1 position command interface.", joint.name.c_str());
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
    "FeetechSystem init: front=%s rear=%s baud=%d "
    "center=%d counts/rad=%.1f range=[%.1f°, %.1f°] "
    "speed=%d acc=%d",
    cfg_.device_front.c_str(), cfg_.device_rear.c_str(), cfg_.baud_rate,
    cfg_.center_position, cfg_.counts_per_radian,
    cfg_.min_angle * 180.0 / M_PI, cfg_.max_angle * 180.0 / M_PI,
    cfg_.servo_speed, cfg_.servo_acceleration);

  return hardware_interface::CallbackReturn::SUCCESS;
}

// export interfaces
std::vector<hardware_interface::StateInterface>
FeetechSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> si;
  for (auto & j : joints_) {
    si.emplace_back(j.name, hardware_interface::HW_IF_POSITION, &j.pos_rad);
    si.emplace_back(j.name, hardware_interface::HW_IF_VELOCITY, &j.vel_rad);
  }
  return si;
}

std::vector<hardware_interface::CommandInterface>
FeetechSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> ci;
  for (auto & j : joints_) {
    ci.emplace_back(j.name, hardware_interface::HW_IF_POSITION, &j.cmd_rad);
  }
  return ci;
}

// on_configure: open serial buses
hardware_interface::CallbackReturn FeetechSystem::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(get_logger(), "Configuring FeetechSystem …");

  if (bus_[0].connected()) bus_[0].disconnect();
  if (bus_[1].connected()) bus_[1].disconnect();

  if (!bus_[0].connect(cfg_.device_front, cfg_.baud_rate, get_logger()) ||
      !bus_[1].connect(cfg_.device_rear,  cfg_.baud_rate, get_logger()))
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Ping all servos to verify connectivity
  for (auto & j : joints_) {
    if (!bus_[j.bus_index].ping(j.servo_id)) {
      RCLCPP_ERROR(get_logger(),
        "STS servo '%s' (ID=%d, bus=%d) not responding!",
        j.name.c_str(), j.servo_id, j.bus_index);
      return hardware_interface::CallbackReturn::ERROR;
    }
    RCLCPP_INFO(get_logger(), "  servo '%s' ID=%d bus=%d — OK",
      j.name.c_str(), j.servo_id, j.bus_index);
  }

  RCLCPP_INFO(get_logger(), "FeetechSystem configured.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

// on_activate: write motion profile ONCE, enable torque, read initial positions
hardware_interface::CallbackReturn FeetechSystem::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(get_logger(), "Activating FeetechSystem …");

  for (auto & j : joints_) {
    auto & bus = bus_[j.bus_index];

    // Write motion profile registers ONCE here. After this the servo's
    // firmware uses its own trapezoidal generator for every goal update.
    // Re-writing acc/speed/time on every cycle (as the previous
    // sync_write_position_speed did) caused the STS3250 to abort the
    // in-progress motion every 20 ms, leaving the wheels stuck.
    if (!bus.set_acceleration(j.servo_id, cfg_.servo_acceleration)) {
      RCLCPP_WARN(get_logger(),
        "  servo '%s': failed to set acceleration", j.name.c_str());
    }
    if (!bus.set_running_speed(j.servo_id, cfg_.servo_speed)) {
      RCLCPP_WARN(get_logger(),
        "  servo '%s': failed to set running speed", j.name.c_str());
    }
    if (!bus.set_running_time(j.servo_id, 0)) {
      RCLCPP_WARN(get_logger(),
        "  servo '%s': failed to set running time", j.name.c_str());
    }

    bus.enable_torque(j.servo_id);

    int pos = bus.read_position(j.servo_id);
    if (pos >= 0) {
      j.pos_rad = j.counts_to_rad(pos, cfg_.counts_per_radian, cfg_.center_position);
      j.cmd_rad = j.pos_rad;  // start with current position as command
    }
    j.vel_rad = 0.0;
  }

  RCLCPP_INFO(get_logger(),
    "FeetechSystem active (motion profile: acc=%d, speed=%d, time=0).",
    cfg_.servo_acceleration, cfg_.servo_speed);
  return hardware_interface::CallbackReturn::SUCCESS;
}

// on_deactivate: disable torque
hardware_interface::CallbackReturn FeetechSystem::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(get_logger(), "Deactivating FeetechSystem …");
  for (auto & j : joints_) {
    bus_[j.bus_index].disable_torque(j.servo_id);
  }
  bus_[0].disconnect();
  bus_[1].disconnect();
  RCLCPP_INFO(get_logger(), "FeetechSystem deactivated.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

// read() — query present positions + speeds from all servos via sync_read
// One sync_read per bus (2 transactions total instead of 4 individual reads)
hardware_interface::return_type FeetechSystem::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  for (int b = 0; b < 2; ++b) {
    std::vector<uint8_t> bus_ids;
    std::vector<int> bus_joint_indices;

    for (int i = 0; i < 4; ++i) {
      if (joints_[i].bus_index == b) {
        bus_ids.push_back(joints_[i].servo_id);
        bus_joint_indices.push_back(i);
      }
    }

    if (bus_ids.empty()) continue;

    std::vector<ServoReadings> readings;
    if (bus_[b].sync_read_pos_speed(bus_ids, readings)) {
      for (size_t k = 0; k < bus_ids.size(); ++k) {
        auto & j = joints_[bus_joint_indices[k]];
        if (readings[k].position >= 0) {
          j.pos_rad = j.counts_to_rad(
            readings[k].position, cfg_.counts_per_radian, cfg_.center_position);
          j.vel_rad = j.speed_counts_to_rad(
            readings[k].speed, cfg_.counts_per_radian);
        }
      }
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "sync_read failed on bus %d, keeping previous values", b);
    }
  }

  return hardware_interface::return_type::OK;
}

// write() — send goal positions only. Motion profile (acc/speed/time)
// was set once in on_activate; the firmware applies it to every goal.
hardware_interface::return_type FeetechSystem::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  for (int b = 0; b < 2; ++b) {
    std::vector<uint8_t>  ids;
    std::vector<uint16_t> positions;

    for (auto & j : joints_) {
      if (j.bus_index != b) continue;

      double clamped = j.cmd_rad;
      if (std::isnan(clamped)) {
        // Controller hasn't written a command yet — hold current pose.
        clamped = j.pos_rad;
      }
      if (clamped < cfg_.min_angle) clamped = cfg_.min_angle;
      if (clamped > cfg_.max_angle) clamped = cfg_.max_angle;

      ids.push_back(j.servo_id);
      positions.push_back(j.rad_to_counts(clamped, cfg_.counts_per_radian, cfg_.center_position));
    }

    if (!ids.empty()) {
      bool ok = bus_[b].sync_write_positions(ids, positions);
      if (!ok) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
          "sync_write_positions failed on bus %d", b);
      }
    }
  }

  return hardware_interface::return_type::OK;
}

}  // namespace feetech_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  feetech_hardware::FeetechSystem, hardware_interface::SystemInterface)
