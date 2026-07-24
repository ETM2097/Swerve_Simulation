#ifndef FEETECH_HARDWARE__STS_COMMS_HPP_
#define FEETECH_HARDWARE__STS_COMMS_HPP_

// Feetech STS servo serial protocol (half-duplex UART)
//
// Used by: STS3215, STS3250, and similar STS/SMS series servos.
// Connected via Feetech USB board (handles TX/RX direction switching).
//
// Packet format (same direction for instruction and status):
//   [0xFF] [0xFF] [ID] [LENGTH] [INSTR/ERROR] [PARAM...] [CHECKSUM]
//
// Checksum = ~(ID + LENGTH + INSTR + PARAM1 + ... + PARAMn) & 0xFF

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace feetech_hardware
{

// STS instruction set
constexpr uint8_t INST_PING       = 0x01;
constexpr uint8_t INST_READ       = 0x02;
constexpr uint8_t INST_WRITE      = 0x03;
constexpr uint8_t INST_REG_WRITE  = 0x04;
constexpr uint8_t INST_ACTION     = 0x05;
constexpr uint8_t INST_SYNC_READ  = 0x82;
constexpr uint8_t INST_SYNC_WRITE = 0x83;
constexpr uint8_t INST_RESET      = 0x06;

constexpr uint8_t BROADCAST_ID    = 0xFE;

// STS3250 register addresses (RAM area)
constexpr uint8_t REG_TORQUE_ENABLE    = 40;   // 1 byte: 0=off, 1=on
constexpr uint8_t REG_ACCELERATION     = 41;   // 1 byte
constexpr uint8_t REG_GOAL_POSITION    = 42;   // 2 bytes (little-endian)
constexpr uint8_t REG_RUNNING_TIME     = 44;   // 2 bytes
constexpr uint8_t REG_RUNNING_SPEED    = 46;   // 2 bytes
constexpr uint8_t REG_PRESENT_POSITION = 56;   // 2 bytes (little-endian)
constexpr uint8_t REG_PRESENT_SPEED    = 58;   // 2 bytes
constexpr uint8_t REG_PRESENT_LOAD     = 60;   // 2 bytes
constexpr uint8_t REG_PRESENT_VOLTAGE  = 62;   // 1 byte
constexpr uint8_t REG_PRESENT_TEMP     = 63;   // 1 byte
constexpr uint8_t REG_MOVING           = 65;   // 1 byte

// Position range
constexpr uint16_t STS_POS_MIN    = 0;
constexpr uint16_t STS_POS_MAX    = 4095;
constexpr uint16_t STS_POS_CENTER = 2048;

// Result of a sync_read (position + speed per servo)
struct ServoReadings
{
  int position = -1;   // raw position (0–4095), -1 on error
  int speed    =  0;   // raw speed with sign bit (bit 15 = direction)
};

// Decode STS signed value (bit 15 = sign, bits 0-14 = magnitude)
inline int decode_sts_signed(uint8_t lo, uint8_t hi)
{
  int raw = (static_cast<int>(hi) << 8) | lo;
  int magnitude = raw & 0x7FFF;
  return (raw & 0x8000) ? -magnitude : magnitude;
}

// StsComms — manages one serial bus with N Feetech STS servos
class StsComms
{
public:
  StsComms() = default;
  ~StsComms() { disconnect(); }

  bool connect(const std::string & device, int baud_rate, const rclcpp::Logger & logger)
  {
    device_ = device;
    logger_ = logger;

    fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY);
    if (fd_ < 0) {
      RCLCPP_ERROR(logger_, "Cannot open STS port '%s': %s", device.c_str(), strerror(errno));
      return false;
    }

    struct termios tty;
    ::memset(&tty, 0, sizeof(tty));
    if (::tcgetattr(fd_, &tty) != 0) {
      RCLCPP_ERROR(logger_, "tcgetattr failed for '%s': %s", device.c_str(), strerror(errno));
      ::close(fd_); fd_ = -1;
      return false;
    }

    speed_t baud = baud_to_speed_t(baud_rate);
    ::cfsetispeed(&tty, baud);
    ::cfsetospeed(&tty, baud);

    // 8N1, no flow control, raw binary
    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~(PARENB | PARODD | CSTOPB | CRTSCTS);
    tty.c_iflag  = 0;
    tty.c_oflag  = 0;
    tty.c_lflag  = 0;
    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 1;  // 100ms read timeout

    if (::tcsetattr(fd_, TCSANOW, &tty) != 0) {
      RCLCPP_ERROR(logger_, "tcsetattr failed for '%s': %s", device.c_str(), strerror(errno));
      ::close(fd_); fd_ = -1;
      return false;
    }

    ::tcflush(fd_, TCIOFLUSH);
    RCLCPP_INFO(logger_, "Connected to STS bus at '%s' (%d baud)", device.c_str(), baud_rate);
    return true;
  }

  void disconnect()
  {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  bool connected() const { return fd_ >= 0; }

  // ping — returns true if servo responds
  bool ping(uint8_t id)
  {
    uint8_t pkt[] = {0xFF, 0xFF, id, 2, INST_PING, 0};
    pkt[5] = checksum(pkt + 2, 3);
    flush_rx();
    if (!tx(pkt, sizeof(pkt))) return false;

    uint8_t resp[6];
    return rx_status(resp, sizeof(resp), id);
  }

  // enable_torque / disable_torque
  bool enable_torque(uint8_t id)  { return write_byte(id, REG_TORQUE_ENABLE, 1); }
  bool disable_torque(uint8_t id) { return write_byte(id, REG_TORQUE_ENABLE, 0); }

  // Motion-profile setters — write ONCE during activation. After this
  // the servo's firmware uses its own trapezoidal trajectory generator
  // for every goal_position update. Re-writing these registers each
  // tick has been observed to abort the in-progress motion on STS3250
  // firmware, so per-cycle writes should only touch goal_position.
  bool set_acceleration(uint8_t id, uint8_t acc)
  { return write_byte(id, REG_ACCELERATION, acc); }

  bool set_running_speed(uint8_t id, uint16_t speed)
  { return write_u16(id, REG_RUNNING_SPEED, speed); }

  bool set_running_time(uint8_t id, uint16_t time)
  { return write_u16(id, REG_RUNNING_TIME, time); }

  // write_position — set goal position for one servo (blocking)

  bool write_position(uint8_t id, uint16_t position)
  {
    return write_u16(id, REG_GOAL_POSITION, position);
  }


  // sync_write_positions — set goal position for multiple servos (no reply)
  // Efficient: single packet for all servos on the bus.

  bool sync_write_positions(const std::vector<uint8_t> & ids,
                            const std::vector<uint16_t> & positions)
  {
    if (ids.size() != positions.size() || ids.empty()) return false;
    if (fd_ < 0) return false;

    const uint8_t start_addr = REG_GOAL_POSITION;
    const uint8_t data_len   = 2;  // 2 bytes per servo (position is uint16)
    const int n = static_cast<int>(ids.size());

    // Packet: [0xFF][0xFF][0xFE][LEN][0x83][addr][data_len] { [IDi][lo][hi] }... [CHK]
    // Total bytes = header(2) + ID(1) + LEN(1) + INST(1) + params + CHK(1) = 6 + params
    const int param_count = 2 + n * (1 + data_len);  // addr + data_len + n*(id + data)
    const int pkt_len = 6 + param_count;
    std::vector<uint8_t> pkt(pkt_len);

    pkt[0] = 0xFF;
    pkt[1] = 0xFF;
    pkt[2] = BROADCAST_ID;
    pkt[3] = static_cast<uint8_t>(param_count + 2);  // LENGTH = params + 2
    pkt[4] = INST_SYNC_WRITE;
    pkt[5] = start_addr;
    pkt[6] = data_len;

    int idx = 7;
    for (int i = 0; i < n; ++i) {
      pkt[idx++] = ids[i];
      pkt[idx++] = static_cast<uint8_t>(positions[i] & 0xFF);        // low byte
      pkt[idx++] = static_cast<uint8_t>((positions[i] >> 8) & 0xFF); // high byte
    }

    pkt[idx] = checksum(pkt.data() + 2, idx - 2);

    flush_rx();
    return tx(pkt.data(), pkt.size());
    // No status reply for sync_write (broadcast)
  }


  // sync_write_position_speed — set goal position, speed, and acceleration
  // for multiple servos in a single packet.
  // Writes 7 bytes per servo starting at REG_ACCELERATION:
  //   [acc][pos_lo][pos_hi][time_lo][time_hi][speed_lo][speed_hi]

  bool sync_write_position_speed(const std::vector<uint8_t> & ids,
                                 const std::vector<uint16_t> & positions,
                                 uint16_t speed, uint8_t acceleration)
  {
    if (ids.size() != positions.size() || ids.empty()) return false;
    if (fd_ < 0) return false;

    const uint8_t start_addr = REG_ACCELERATION;
    const uint8_t data_per_servo = 7;  // acc(1) + pos(2) + time(2) + speed(2)
    const int n = static_cast<int>(ids.size());

    // Total bytes = header(2) + ID(1) + LEN(1) + INST(1) + params + CHK(1) = 6 + params
    const int param_count = 2 + n * (1 + data_per_servo);
    const int pkt_len = 6 + param_count;
    std::vector<uint8_t> pkt(pkt_len);

    pkt[0] = 0xFF;
    pkt[1] = 0xFF;
    pkt[2] = BROADCAST_ID;
    pkt[3] = static_cast<uint8_t>(param_count + 2);
    pkt[4] = INST_SYNC_WRITE;
    pkt[5] = start_addr;
    pkt[6] = data_per_servo;

    int idx = 7;
    for (int i = 0; i < n; ++i) {
      pkt[idx++] = ids[i];
      pkt[idx++] = acceleration;
      pkt[idx++] = static_cast<uint8_t>(positions[i] & 0xFF);
      pkt[idx++] = static_cast<uint8_t>((positions[i] >> 8) & 0xFF);
      pkt[idx++] = 0;  // running_time low
      pkt[idx++] = 0;  // running_time high
      pkt[idx++] = static_cast<uint8_t>(speed & 0xFF);
      pkt[idx++] = static_cast<uint8_t>((speed >> 8) & 0xFF);
    }

    pkt[idx] = checksum(pkt.data() + 2, idx - 2);

    flush_rx();
    return tx(pkt.data(), pkt.size());
  }


  // sync_read_pos_speed — read present position + speed from multiple servos
  // in a single transaction (one request, N responses).
  // Much more efficient than N individual read_position calls.

  bool sync_read_pos_speed(const std::vector<uint8_t> & ids,
                           std::vector<ServoReadings> & out)
  {
    if (ids.empty() || fd_ < 0) return false;

    const uint8_t start_addr = REG_PRESENT_POSITION;
    const uint8_t data_len = 4;  // 2 bytes position + 2 bytes speed
    const int n = static_cast<int>(ids.size());

    // Sync read packet:
    // [0xFF][0xFF][0xFE][LEN][0x82][addr][data_len][id1]...[idn][CHK]
    const int pkt_len = 7 + n + 1;
    std::vector<uint8_t> pkt(pkt_len);

    pkt[0] = 0xFF;
    pkt[1] = 0xFF;
    pkt[2] = BROADCAST_ID;
    pkt[3] = static_cast<uint8_t>(n + 4);  // LENGTH
    pkt[4] = INST_SYNC_READ;
    pkt[5] = start_addr;
    pkt[6] = data_len;

    for (int i = 0; i < n; ++i) {
      pkt[7 + i] = ids[i];
    }
    pkt[7 + n] = checksum(pkt.data() + 2, 5 + n);

    flush_rx();
    if (!tx(pkt.data(), pkt.size())) return false;

    // Each servo responds with a standard status packet:
    // [0xFF][0xFF][ID][6][ERR][pos_lo][pos_hi][spd_lo][spd_hi][CHK] = 10 bytes
    out.resize(n);
    bool all_ok = true;
    for (int i = 0; i < n; ++i) {
      uint8_t resp[10];
      if (!rx_status(resp, 10, ids[i])) {
        out[i].position = -1;
        out[i].speed = 0;
        all_ok = false;
        continue;
      }
      out[i].position = static_cast<int>(resp[5]) | (static_cast<int>(resp[6]) << 8);
      out[i].speed    = static_cast<int>(resp[7]) | (static_cast<int>(resp[8]) << 8);
    }

    return all_ok;
  }


  // read_position — read present position of one servo
  // Returns raw position (0-4095), or -1 on failure.

  int read_position(uint8_t id)
  {
    return read_u16(id, REG_PRESENT_POSITION);
  }

private:

  // Low-level helpers


  bool write_byte(uint8_t id, uint8_t addr, uint8_t value)
  {
    uint8_t pkt[] = {0xFF, 0xFF, id, 4, INST_WRITE, addr, value, 0};
    pkt[7] = checksum(pkt + 2, 5);
    flush_rx();
    if (!tx(pkt, sizeof(pkt))) return false;

    uint8_t resp[6];
    return rx_status(resp, sizeof(resp), id);
  }

  bool write_u16(uint8_t id, uint8_t addr, uint16_t value)
  {
    uint8_t lo = static_cast<uint8_t>(value & 0xFF);
    uint8_t hi = static_cast<uint8_t>((value >> 8) & 0xFF);
    uint8_t pkt[] = {0xFF, 0xFF, id, 5, INST_WRITE, addr, lo, hi, 0};
    pkt[8] = checksum(pkt + 2, 6);
    flush_rx();
    if (!tx(pkt, sizeof(pkt))) return false;

    uint8_t resp[6];
    return rx_status(resp, sizeof(resp), id);
  }

  // Returns uint16 value on success, -1 on failure
  int read_u16(uint8_t id, uint8_t addr)
  {
    uint8_t pkt[] = {0xFF, 0xFF, id, 4, INST_READ, addr, 2, 0};
    pkt[7] = checksum(pkt + 2, 5);
    flush_rx();
    if (!tx(pkt, sizeof(pkt))) return -1;

    // Expected response: [0xFF][0xFF][ID][4][ERR][lo][hi][CHK] = 8 bytes
    uint8_t resp[8];
    if (!rx_status(resp, sizeof(resp), id)) return -1;

    // resp[5] = low byte, resp[6] = high byte
    return static_cast<int>(resp[5]) | (static_cast<int>(resp[6]) << 8);
  }

  static uint8_t checksum(const uint8_t * data, int len)
  {
    uint8_t sum = 0;
    for (int i = 0; i < len; ++i) {
      sum += data[i];
    }
    return ~sum;
  }

  bool tx(const uint8_t * data, size_t len)
  {
    ssize_t written = ::write(fd_, data, len);
    if (written != static_cast<ssize_t>(len)) {
      RCLCPP_WARN_THROTTLE(logger_, *rclcpp::Clock::make_shared(), 2000,
        "STS tx short write on '%s': %zd/%zu", device_.c_str(), written, len);
      return false;
    }
    ::tcdrain(fd_);  // wait until all data is physically sent
    return true;
  }

  // Read a status packet into buf (expected_len bytes).
  // Validates header, ID, and checksum.
  bool rx_status(uint8_t * buf, int expected_len, uint8_t expected_id)
  {
    int total = 0;
    int attempts = 0;
    while (total < expected_len && attempts < 10) {
      ssize_t n = ::read(fd_, buf + total, expected_len - total);
      if (n > 0) {
        total += static_cast<int>(n);
      } else if (n == 0 || (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))) {
        attempts++;
        continue;
      } else {
        RCLCPP_WARN_THROTTLE(logger_, *rclcpp::Clock::make_shared(), 2000,
          "STS rx error on '%s': %s", device_.c_str(), strerror(errno));
        return false;
      }
    }

    if (total < expected_len) {
      RCLCPP_WARN_THROTTLE(logger_, *rclcpp::Clock::make_shared(), 2000,
        "STS rx timeout on '%s': got %d/%d bytes", device_.c_str(), total, expected_len);
      return false;
    }

    // Validate header
    if (buf[0] != 0xFF || buf[1] != 0xFF) return false;
    if (buf[2] != expected_id) return false;

    // Validate checksum (covers bytes 2..end-1)
    uint8_t expected_chk = checksum(buf + 2, expected_len - 3);
    if (buf[expected_len - 1] != expected_chk) {
      RCLCPP_WARN_THROTTLE(logger_, *rclcpp::Clock::make_shared(), 2000,
        "STS checksum mismatch on '%s' for ID %d", device_.c_str(), expected_id);
      return false;
    }

    // Check error byte
    if (buf[4] != 0) {
      RCLCPP_WARN_THROTTLE(logger_, *rclcpp::Clock::make_shared(), 2000,
        "STS servo ID %d error=0x%02X on '%s'", expected_id, buf[4], device_.c_str());
    }

    return true;
  }

  void flush_rx()
  {
    if (fd_ >= 0) ::tcflush(fd_, TCIFLUSH);
  }

  static speed_t baud_to_speed_t(int baud)
  {
    switch (baud) {
      case 115200:  return B115200;
      case 230400:  return B230400;
      case 460800:  return B460800;
      case 500000:  return B500000;
      case 576000:  return B576000;
      case 921600:  return B921600;
      case 1000000: return B1000000;
      default:
        return B1000000;
    }
  }

  int fd_ = -1;
  std::string device_;
  rclcpp::Logger logger_{rclcpp::get_logger("sts_comms")};
};

}  // namespace feetech_hardware

#endif  // FEETECH_HARDWARE__STS_COMMS_HPP_
