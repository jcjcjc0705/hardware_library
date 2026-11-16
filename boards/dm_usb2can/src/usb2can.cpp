// dm_usb2can/Usb2Can: DAMIAO USB2CAN adapter, as a hw_transport::CanBus.
//
// The adapter is a USB CDC serial port (921600 baud) with its own framing:
//   send    30 bytes  55 AA 1E 03 | count u32 = 1 | interval u32 = 10 | 00 |
//                     CAN ID u32 LE | 00 | DLC | 00 00 | data[8] | 00
//   receive 16 bytes  AA | 11 | DLC (low nibble) | CAN ID u32 LE | data[8] | 55
// Only standard data frames are sent; that is all DAMIAO and OID devices use.
//
// Behaviour measured with the adapter (see the vendor-side Python libraries):
//  - one frame per write(): several frames in one write are all dropped;
//  - replies that arrive after the port stops being read stay queued in the adapter, and
//    every later reply then comes a few frames late, so close() reads for a moment first;
//  - with no device on the bus acknowledging frames, the adapter's buffer fills and writes
//    stall, hence the short write timeout.

#include <algorithm>
#include <cstdio>
#include <array>
#include <atomic>
#include <chrono>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>

#include "hw_transport/can_bus.hpp"
#include "hw_transport/serial_port.hpp"

namespace dm_usb2can
{

namespace
{
constexpr std::size_t kTxSize = 30;
constexpr std::size_t kRxSize = 16;
constexpr std::array<std::uint8_t, kTxSize> kTxTemplate = {
  0x55, 0xAA, 0x1E, 0x03, 0x01, 0x00, 0x00, 0x00,
  0x0A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

int param_int(const hw_transport::Params & params, const std::string & key, int fallback)
{
  const auto it = params.find(key);
  return it == params.end() ? fallback : std::stoi(it->second);
}
}  // namespace

class Usb2Can : public hw_transport::CanBus
{
public:
  ~Usb2Can() override {close();}

  /// params: baudrate (921600), write_timeout_ms (20), stats_period (seconds between traffic
  /// logs: frames/s sent, received and refused; 0 = off)
  void open(const std::string & port, const hw_transport::Params & params) override
  {
    if (running_) {throw std::runtime_error("Usb2Can: " + port_ + " is already open");}
    write_timeout_ms_ = param_int(params, "write_timeout_ms", 20);
    stats_period_ = param_int(params, "stats_period", 0);
    const auto trace = params.find("trace_file");
    if (trace != params.end()) {trace_ = std::fopen(trace->second.c_str(), "w");}
    trace_start_ = std::chrono::steady_clock::now();
    serial_.open(port, param_int(params, "baudrate", 921600));
    port_ = port;
    running_ = true;
    rx_thread_ = std::thread([this] {rx_loop();});
  }

  void close() override
  {
    if (!running_) {return;}
    // Collect the replies to the last frames sent before we stop reading (see top).
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    running_ = false;
    if (rx_thread_.joinable()) {rx_thread_.join();}
    serial_.close();
    if (trace_) {std::fclose(trace_); trace_ = nullptr;}
  }

  bool is_open() const override {return serial_.is_open();}

  bool send(const hw_transport::CanFrame & frame) override
  {
    if (frame.extended || frame.remote || frame.len > 8 || frame.id > 0x7FF) {return false;}
    std::array<std::uint8_t, kTxSize> out = kTxTemplate;
    out[13] = static_cast<std::uint8_t>(frame.id & 0xFF);
    out[14] = static_cast<std::uint8_t>(frame.id >> 8);
    out[18] = frame.len;
    std::copy_n(frame.data.begin(), frame.len, out.begin() + 21);
    std::lock_guard<std::mutex> lock(tx_mutex_);
    const bool ok = serial_.write(out.data(), out.size(), write_timeout_ms_);
    ++(ok ? tx_count_ : refused_count_);
    if (trace_) {trace_frame(ok ? "TX" : "TX-REFUSED", frame);}
    return ok;
  }

private:
  void rx_loop()
  {
    std::vector<std::uint8_t> buffer;
    buffer.reserve(4096);
    std::uint8_t chunk[512];
    bool reported = false;
    auto next_stats = std::chrono::steady_clock::now() + std::chrono::seconds(stats_period_);
    std::uint64_t last_tx = 0, last_rx = 0, last_refused = 0;
    while (running_) {
      if (stats_period_ > 0 && std::chrono::steady_clock::now() >= next_stats) {
        const std::uint64_t tx = tx_count_, rx = rx_count_, refused = refused_count_;
        RCLCPP_INFO(
          rclcpp::get_logger("dm_usb2can"),
          "%s: sent %.0f/s, received %.0f/s, refused %.0f/s; longest wait for data %.1f ms, "
          "longest dispatch %.2f ms, adapter status frames %lu", port_.c_str(),
          double(tx - last_tx) / stats_period_, double(rx - last_rx) / stats_period_,
          double(refused - last_refused) / stats_period_, max_gap_ms_, max_dispatch_ms_,
          static_cast<unsigned long>(status_count_.load()));
        last_tx = tx; last_rx = rx; last_refused = refused;
        max_gap_ms_ = 0.0; max_dispatch_ms_ = 0.0;
        next_stats += std::chrono::seconds(stats_period_);
      }
      const auto before_read = std::chrono::steady_clock::now();
      const ssize_t n = serial_.read(chunk, sizeof(chunk), 100);
      const auto after_read = std::chrono::steady_clock::now();
      if (n > 0) {
        max_gap_ms_ = std::max(
          max_gap_ms_, std::chrono::duration<double, std::milli>(after_read - before_read).count());
      }
      if (n < 0) {
        if (!reported) {
          RCLCPP_ERROR(
            rclcpp::get_logger("dm_usb2can"), "%s: read failed (unplugged?)", port_.c_str());
          reported = true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        continue;
      }
      reported = false;
      if (n == 0) {continue;}
      buffer.insert(buffer.end(), chunk, chunk + n);

      std::size_t i = 0;
      while (i + kRxSize <= buffer.size()) {
        if (buffer[i] == 0xAA && buffer[i + kRxSize - 1] == 0x55) {
          const auto t0 = std::chrono::steady_clock::now();
          handle(&buffer[i]);
          max_dispatch_ms_ = std::max(
            max_dispatch_ms_,
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
          i += kRxSize;
        } else {
          ++i;  // resynchronise on noise
        }
      }
      buffer.erase(buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(i));
      if (buffer.size() > 4096) {
        buffer.erase(buffer.begin(), buffer.end() - kRxSize);
      }
    }
  }

  void handle(const std::uint8_t * raw)
  {
    if (raw[1] != 0x11) {  // 0x11: a received CAN frame; others are adapter status
      ++status_count_;
      if (trace_) {
        std::lock_guard<std::mutex> lock(trace_mutex_);
        const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - trace_start_).count();
        std::fprintf(trace_, "%.6f ADAPTER", t);
        for (std::size_t i = 0; i < kRxSize; ++i) {std::fprintf(trace_, " %02X", raw[i]);}
        std::fprintf(trace_, "\n");
      }
      return;
    }
    ++rx_count_;
    hw_transport::CanFrame frame;
    frame.len = std::min<std::uint8_t>(raw[2] & 0x0F, 8);
    frame.id = static_cast<std::uint32_t>(raw[3]) | (static_cast<std::uint32_t>(raw[4]) << 8) |
      (static_cast<std::uint32_t>(raw[5]) << 16) | (static_cast<std::uint32_t>(raw[6]) << 24);
    frame.extended = frame.id > 0x7FF;
    std::memcpy(frame.data.data(), raw + 7, 8);  // all 8 bytes, whatever the DLC says
    if (trace_) {trace_frame("RX", frame);}
    dispatch(frame);
  }

  void trace_frame(const char * dir, const hw_transport::CanFrame & f)
  {
    std::lock_guard<std::mutex> lock(trace_mutex_);
    const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - trace_start_).count();
    std::fprintf(trace_, "%.6f %s %s\n", t, dir, hw_transport::to_string(f).c_str());
  }

  std::FILE * trace_ = nullptr;
  std::mutex trace_mutex_;
  std::chrono::steady_clock::time_point trace_start_;
  hw_transport::SerialPort serial_;
  std::string port_;
  int write_timeout_ms_ = 20;
  int stats_period_ = 0;
  double max_gap_ms_ = 0.0, max_dispatch_ms_ = 0.0;  // RX thread only
  std::atomic<std::uint64_t> tx_count_{0}, rx_count_{0}, refused_count_{0}, status_count_{0};
  std::mutex tx_mutex_;
  std::atomic<bool> running_{false};
  std::thread rx_thread_;
};

}  // namespace dm_usb2can

PLUGINLIB_EXPORT_CLASS(dm_usb2can::Usb2Can, hw_transport::CanBus)
