#pragma once

// WitMotion standard serial protocol (Yahboom CMP10A): no ROS, header-only.
//
// Every packet is 11 bytes, 55 TYPE D0..D7 SUM: SUM is the low byte of the first ten bytes' sum and
// D0..D7 are four little-endian int16. The module sends one set per output period, in TYPE order
// (0x51 acceleration, 0x52 angular velocity, 0x53 angle, ..., 0x59 quaternion), for the packets its
// RSW register (0x02, bit n = TYPE 0x50 + n) enables. A register read (FF AA 27 <reg> 00) is
// answered by a 0x5F packet holding registers reg..reg+3.

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace cmp10a_imu_hardware
{
namespace protocol
{

constexpr std::uint8_t kHeader = 0x55;
constexpr std::size_t kFrameSize = 11;
constexpr std::uint8_t kAccel = 0x51;
constexpr std::uint8_t kGyro = 0x52;
constexpr std::uint8_t kAngle = 0x53;
constexpr std::uint8_t kQuaternion = 0x59;
constexpr std::uint8_t kRegisters = 0x5F;

constexpr std::uint8_t kRegRsw = 0x02;     // output content, bit n = TYPE 0x50 + n
constexpr std::uint8_t kRegRrate = 0x03;   // output rate code
constexpr std::uint8_t kRegAxis6 = 0x24;   // 0 = 9-axis, 1 = 6-axis

constexpr double kGravity = 9.80665;
constexpr double kPi = 3.14159265358979323846;
constexpr double kAccelScale = 16.0 * kGravity / 32768.0;           // LSB -> m/s^2 (+-16 g)
constexpr double kGyroScale = 2000.0 / 32768.0 * kPi / 180.0;       // LSB -> rad/s (+-2000 deg/s)
constexpr double kQuaternionScale = 1.0 / 32768.0;

struct Frame
{
  std::uint8_t type = 0;
  std::array<std::int16_t, 4> data{};
  std::uint16_t u16(std::size_t i) const {return static_cast<std::uint16_t>(data[i]);}
};

/// Splits a byte stream, cut anywhere, into checksum-valid frames. A 0x55 followed by a TYPE outside
/// 0x50..0x5F is not a header; a header whose checksum fails counts as an error and the search
/// resumes one byte later.
class Parser
{
public:
  template<class OnFrame>
  void feed(const std::uint8_t * bytes, std::size_t size, OnFrame && on_frame)
  {
    buf_.insert(buf_.end(), bytes, bytes + size);
    std::size_t pos = 0;
    const std::size_t n = buf_.size();
    while (pos < n) {
      if (buf_[pos] != kHeader) {++pos; continue;}
      if (n - pos < 2) {break;}
      if (buf_[pos + 1] < 0x50 || buf_[pos + 1] > 0x5F) {++pos; continue;}
      if (n - pos < kFrameSize) {break;}
      std::uint8_t sum = 0;
      for (std::size_t i = 0; i < 10; ++i) {sum = static_cast<std::uint8_t>(sum + buf_[pos + i]);}
      if (sum != buf_[pos + 10]) {++errors_; ++pos; continue;}
      Frame f;
      f.type = buf_[pos + 1];
      for (std::size_t i = 0; i < 4; ++i) {
        f.data[i] = static_cast<std::int16_t>(
          static_cast<std::uint16_t>(buf_[pos + 2 + 2 * i]) |
          static_cast<std::uint16_t>(buf_[pos + 3 + 2 * i]) << 8);
      }
      on_frame(f);
      pos += kFrameSize;
    }
    buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(pos));
  }
  void reset() {buf_.clear();}
  std::size_t checksum_errors() const {return errors_;}

private:
  std::vector<std::uint8_t> buf_;
  std::size_t errors_ = 0;
};

inline std::array<std::uint8_t, 5> read_command(std::uint8_t reg)
{
  return {0xFF, 0xAA, 0x27, reg, 0x00};
}

/// RRATE code -> Hz (0 for "single" / "none" / unknown).
inline double rate_hz(std::uint16_t code)
{
  switch (code) {
    case 0x01: return 0.2;
    case 0x02: return 0.5;
    case 0x03: return 1.0;
    case 0x04: return 2.0;
    case 0x05: return 5.0;
    case 0x06: return 10.0;
    case 0x07: return 20.0;
    case 0x08: return 50.0;
    case 0x09: return 100.0;
    case 0x0B: return 200.0;
    default: return 0.0;
  }
}

/// The TYPE of the last packet of each set (the highest enabled RSW bit), or 0 if none is enabled.
inline std::uint8_t last_type(std::uint16_t rsw)
{
  for (int bit = 10; bit >= 0; --bit) {
    if (rsw >> bit & 1u) {return static_cast<std::uint8_t>(0x50 + bit);}
  }
  return 0;
}

/// How the IMU sits in the robot: base axis i = sign[i] * IMU axis index[i]. Written as three
/// tokens, the IMU axis along the base's x, y and z: "x y z" (aligned), "-y x z" (turned +90 deg
/// about z), ... Only proper rotations (no mirror) are accepted.
struct AxisMap
{
  std::array<int, 3> index{0, 1, 2};
  std::array<double, 3> sign{1.0, 1.0, 1.0};
  std::array<double, 4> q_ib{1.0, 0.0, 0.0, 0.0};   // w x y z: base frame in the IMU frame

  static AxisMap parse(const std::string & text)
  {
    AxisMap m;
    std::array<bool, 3> used{false, false, false};
    std::size_t k = 0;
    std::size_t i = 0;
    while (i < text.size()) {
      if (text[i] == ' ' || text[i] == ',') {++i; continue;}
      if (k == 3) {throw std::invalid_argument("axes: more than three axes in '" + text + "'");}
      double sign = 1.0;
      if (text[i] == '-' || text[i] == '+') {sign = text[i] == '-' ? -1.0 : 1.0; ++i;}
      if (i >= text.size() || text[i] < 'x' || text[i] > 'z') {
        throw std::invalid_argument("axes: expected x, y or z in '" + text + "'");
      }
      const int axis = text[i] - 'x';
      if (used[axis]) {throw std::invalid_argument("axes: an axis appears twice in '" + text + "'");}
      used[axis] = true;
      m.index[k] = axis;
      m.sign[k] = sign;
      ++k;
      ++i;
    }
    if (k != 3) {throw std::invalid_argument("axes: need three axes, e.g. \"x y z\", got '" + text + "'");}
    // R_bi (IMU vector -> base vector): row k is sign[k] * e_index[k].
    double r[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
    for (int row = 0; row < 3; ++row) {r[row][m.index[row]] = m.sign[row];}
    const double det =
      r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1]) -
      r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0]) +
      r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]);
    if (det < 0) {throw std::invalid_argument("axes: '" + text + "' is a mirror image, not a rotation");}
    // q_bi from R_bi, then q_ib = conj(q_bi): the base's orientation is q_wi * q_ib.
    const double tr = r[0][0] + r[1][1] + r[2][2];
    double w, x, y, z;
    if (tr > 0) {
      const double s = std::sqrt(tr + 1.0) * 2.0;
      w = 0.25 * s; x = (r[2][1] - r[1][2]) / s; y = (r[0][2] - r[2][0]) / s; z = (r[1][0] - r[0][1]) / s;
    } else if (r[0][0] > r[1][1] && r[0][0] > r[2][2]) {
      const double s = std::sqrt(1.0 + r[0][0] - r[1][1] - r[2][2]) * 2.0;
      w = (r[2][1] - r[1][2]) / s; x = 0.25 * s; y = (r[0][1] + r[1][0]) / s; z = (r[0][2] + r[2][0]) / s;
    } else if (r[1][1] > r[2][2]) {
      const double s = std::sqrt(1.0 + r[1][1] - r[0][0] - r[2][2]) * 2.0;
      w = (r[0][2] - r[2][0]) / s; x = (r[0][1] + r[1][0]) / s; y = 0.25 * s; z = (r[1][2] + r[2][1]) / s;
    } else {
      const double s = std::sqrt(1.0 + r[2][2] - r[0][0] - r[1][1]) * 2.0;
      w = (r[1][0] - r[0][1]) / s; x = (r[0][2] + r[2][0]) / s; y = (r[1][2] + r[2][1]) / s; z = 0.25 * s;
    }
    m.q_ib = {w, -x, -y, -z};
    return m;
  }

  std::array<double, 3> vector(const std::array<double, 3> & v) const
  {
    return {sign[0] * v[index[0]], sign[1] * v[index[1]], sign[2] * v[index[2]]};
  }

  /// IMU orientation (w x y z, IMU frame in the world) -> the base's, normalized.
  std::array<double, 4> orientation(const std::array<double, 4> & q) const
  {
    const auto & p = q_ib;
    std::array<double, 4> o = {
      q[0] * p[0] - q[1] * p[1] - q[2] * p[2] - q[3] * p[3],
      q[0] * p[1] + q[1] * p[0] + q[2] * p[3] - q[3] * p[2],
      q[0] * p[2] - q[1] * p[3] + q[2] * p[0] + q[3] * p[1],
      q[0] * p[3] + q[1] * p[2] - q[2] * p[1] + q[3] * p[0]};
    const double n = std::sqrt(o[0] * o[0] + o[1] * o[1] + o[2] * o[2] + o[3] * o[3]);
    if (n > 0) {for (auto & c : o) {c /= n;}}
    return o;
  }
};

}  // namespace protocol
}  // namespace cmp10a_imu_hardware
