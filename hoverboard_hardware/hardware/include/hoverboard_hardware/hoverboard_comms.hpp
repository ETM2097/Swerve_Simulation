#ifndef HOVERBOARD_HARDWARE__HOVERBOARD_COMMS_HPP_
#define HOVERBOARD_HARDWARE__HOVERBOARD_COMMS_HPP_

// POSIX serial headers — no external library dependency
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <string>

#include "rclcpp/rclcpp.hpp"

namespace hoverboard_hardware
{

// ---------------------------------------------------------------------------
// EFeru hoverboard-firmware-hack-FOC  — USART binary protocol
//
// The firmware is configured in SPEED mode with USART2 enabled (unmodified).
//
// Motor mixing applied by the firmware:
//   Left  motor speed = speed + steer      (cmd2 + cmd1)
//   Right motor speed = speed - steer      (cmd2 - cmd1)
//
// To drive left and right wheels independently, the caller must de-mix:
//   steer = (cmd_left - cmd_right) / 2
//   speed = (cmd_left + cmd_right) / 2
//
// Speed units: [-1000, 1000] where ±1000 ≈ max motor RPM.
// Use the speed_scale parameter (rad/s → EFeru units) to calibrate.
//
// Protocol details (verified with real hardware):
//   Start marker: 0xABCD (little-endian: bytes 0xCD 0xAB on the wire)
//   Command frame:  8 bytes  — [start][steer][speed][checksum]
//   Feedback frame: 20 bytes — [start][cmd1][cmd2][speedR][speedL][batV][temp][hallPosR][hallPosL][checksum]
// ---------------------------------------------------------------------------

#pragma pack(push, 1)

// 8-byte frame sent by ROS2 → board
struct SerialCommand
{
  uint16_t start  = 0xABCD;
  int16_t  steer  = 0;   // (cmd_left - cmd_right) / 2  [EFeru units]
  int16_t  speed  = 0;   // (cmd_left + cmd_right) / 2  [EFeru units]
  uint16_t checksum;

  void compute_checksum()
  {
    checksum = start ^ static_cast<uint16_t>(steer) ^ static_cast<uint16_t>(speed);
  }
};

// 20-byte frame sent by board -> ROS2 continuously (50 Hz)
struct SerialFeedback
{
  uint16_t start;        // 0xABCD
  int16_t  cmd1;         // echoed steer command
  int16_t  cmd2;         // echoed speed command
  int16_t  speedR_meas;  // measured right motor speed  [EFeru units]
  int16_t  speedL_meas;  // measured left  motor speed  [EFeru units]
  int16_t  batVoltage;   // battery voltage × 100  (mV)
  int16_t  boardTemp;    // board temperature × 10 (°C)
  int16_t  hallPosR;     // accumulated hall ticks, right motor (wraps at ±32767)
  int16_t  hallPosL;     // accumulated hall ticks, left  motor (wraps at ±32767)
  uint16_t checksum;

  bool verify_checksum() const
  {
    uint16_t expected = start
      ^ static_cast<uint16_t>(cmd1)
      ^ static_cast<uint16_t>(cmd2)
      ^ static_cast<uint16_t>(speedR_meas)
      ^ static_cast<uint16_t>(speedL_meas)
      ^ static_cast<uint16_t>(batVoltage)
      ^ static_cast<uint16_t>(boardTemp)
      ^ static_cast<uint16_t>(hallPosR)
      ^ static_cast<uint16_t>(hallPosL);
    return expected == checksum;
  }
};

#pragma pack(pop)

static_assert(sizeof(SerialCommand)  ==  8, "SerialCommand must be 8 bytes");
static_assert(sizeof(SerialFeedback) == 20, "SerialFeedback must be 20 bytes");


// ---------------------------------------------------------------------------
// HoverboardComms — manages one serial port connection to one EFeru board
// ---------------------------------------------------------------------------
class HoverboardComms
{
public:
  HoverboardComms() = default;

  ~HoverboardComms()
  {
    disconnect();
  }

  // Open the serial port and configure it for binary communication at baud_rate.
  // Returns true on success.
  bool connect(const std::string & device, int baud_rate, const rclcpp::Logger & logger)
  {
    device_ = device;
    logger_ = logger;

    fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      RCLCPP_ERROR(logger_, "Cannot open serial port '%s': %s", device.c_str(), strerror(errno));
      return false;
    }

    struct termios tty;
    ::memset(&tty, 0, sizeof(tty));
    if (::tcgetattr(fd_, &tty) != 0) {
      RCLCPP_ERROR(logger_, "tcgetattr failed for '%s': %s", device.c_str(), strerror(errno));
      ::close(fd_);
      fd_ = -1;
      return false;
    }

    speed_t baud = baud_to_speed_t(baud_rate);
    ::cfsetispeed(&tty, baud);
    ::cfsetospeed(&tty, baud);

    // 8N1, no flow control, raw binary mode
    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~(PARENB | PARODD | CSTOPB | CRTSCTS);
    tty.c_iflag  = 0;
    tty.c_oflag  = 0;
    tty.c_lflag  = 0;
    tty.c_cc[VMIN]  = 0;  // non-blocking read
    tty.c_cc[VTIME] = 0;

    if (::tcsetattr(fd_, TCSANOW, &tty) != 0) {
      RCLCPP_ERROR(logger_, "tcsetattr failed for '%s': %s", device.c_str(), strerror(errno));
      ::close(fd_);
      fd_ = -1;
      return false;
    }

    ::tcflush(fd_, TCIOFLUSH);
    buf_len_ = 0;
    RCLCPP_INFO(logger_, "Connected to hoverboard board at '%s' (%d baud)", device.c_str(), baud_rate);
    return true;
  }

  void disconnect()
  {
    if (fd_ >= 0) {
      // Send zero command before closing so motors stop
      send_command(0, 0);
      ::close(fd_);
      fd_ = -1;
    }
    buf_len_ = 0;
  }

  bool connected() const { return fd_ >= 0; }

  // Send speed command.
  // left_cmd  = desired left  motor speed in EFeru units [-1000, 1000]
  // right_cmd = desired right motor speed in EFeru units [-1000, 1000]
  // The firmware mixing is undone here: steer = (L - R)/2, speed = (L + R)/2
  void send_command(int16_t left_cmd, int16_t right_cmd)
  {
    if (fd_ < 0) return;

    SerialCommand cmd;
    cmd.steer = static_cast<int16_t>((left_cmd - right_cmd) / 2);
    cmd.speed = static_cast<int16_t>((left_cmd + right_cmd) / 2);
    cmd.compute_checksum();

    ssize_t written = ::write(fd_, &cmd, sizeof(cmd));
    if (written != static_cast<ssize_t>(sizeof(cmd))) {
      RCLCPP_WARN_THROTTLE(logger_, *rclcpp::Clock::make_shared(), 2000,
        "Short write to '%s': wrote %zd of %zu bytes", device_.c_str(), written, sizeof(cmd));
    }
  }

  // Drain the serial buffer and parse any complete frames.
  // Fills fb with the most recent valid feedback frame.
  // Returns true if at least one valid frame was parsed since last call.
  bool read_feedback(SerialFeedback & fb)
  {
    if (fd_ < 0) return false;

    // Read all available bytes into buffer (O_NONBLOCK: returns immediately)
    constexpr int kMaxRead = 128;
    uint8_t tmp[kMaxRead];
    ssize_t n = ::read(fd_, tmp, kMaxRead);
    if (n > 0) {
      int space = static_cast<int>(sizeof(buf_)) - buf_len_;
      if (n > space) {
        // Buffer overflow — drop oldest data
        int drop = static_cast<int>(n) - space;
        ::memmove(buf_, buf_ + drop, buf_len_ - drop);
        buf_len_ -= drop;
      }
      ::memcpy(buf_ + buf_len_, tmp, n);
      buf_len_ += static_cast<int>(n);
    } else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
      RCLCPP_WARN_THROTTLE(logger_, *rclcpp::Clock::make_shared(), 2000,
        "Read error on '%s': %s", device_.c_str(), strerror(errno));
    }

    return try_parse_feedback(fb);
  }

  float last_bat_voltage_V() const
  {
    return last_bat_mv_ * 0.01f;  // stored as mV×100 -> V
  }

  float last_board_temp_C() const
  {
    return last_board_temp_dC_ * 0.1f;  // stored as °C×10 -> °C
  }

private:
  // Scan buf_ for a valid SerialFeedback frame.
  // Keeps the latest valid frame and removes consumed bytes from the buffer.
  // Returns true if at least one valid frame found.
  bool try_parse_feedback(SerialFeedback & out)
  {
    constexpr int kFrameSize = static_cast<int>(sizeof(SerialFeedback));
    bool got_frame = false;

    int i = 0;
    while (i + 1 < buf_len_) {
      // Look for 0xABCD start marker (little-endian: 0xCD 0xAB on wire)
      if (buf_[i] != 0xCD || buf_[i + 1] != 0xAB) {
        i++;
        continue;
      }

      // Need a full frame from here
      if (i + kFrameSize > buf_len_) {
        // Partial frame — keep from i onwards
        ::memmove(buf_, buf_ + i, buf_len_ - i);
        buf_len_ -= i;
        return got_frame;
      }

      SerialFeedback candidate;
      ::memcpy(&candidate, buf_ + i, kFrameSize);

      if (candidate.verify_checksum()) {
        out = candidate;
        last_bat_mv_       = candidate.batVoltage;
        last_board_temp_dC_ = candidate.boardTemp;
        got_frame = true;
        // Advance past this frame and keep looking for even newer ones
        i += kFrameSize;
      } else {
        // Bad checksum — skip this byte and retry
        i++;
      }
    }

    // Discard all consumed bytes (keep tail that might be start of next frame)
    if (i > 0) {
      ::memmove(buf_, buf_ + i, buf_len_ - i);
      buf_len_ -= i;
    }
    return got_frame;
  }

  static speed_t baud_to_speed_t(int baud)
  {
    switch (baud) {
      case 9600:   return B9600;
      case 19200:  return B19200;
      case 38400:  return B38400;
      case 57600:  return B57600;
      case 115200: return B115200;
      case 230400: return B230400;
      default:
        return B115200;
    }
  }

  int fd_ = -1;
  std::string device_;
  rclcpp::Logger logger_{rclcpp::get_logger("hoverboard_comms")};

  // Incoming byte buffer (holds ~14 feedback frames)
  uint8_t buf_[256];
  int     buf_len_ = 0;

  int16_t last_bat_mv_        = 0;
  int16_t last_board_temp_dC_ = 0;
};

}  // namespace hoverboard_hardware

#endif  // HOVERBOARD_HARDWARE__HOVERBOARD_COMMS_HPP_
