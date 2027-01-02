// fts_monitor — lee el estado del FTS por I-08 y lo publica en ROS 2 (SR-MSN-010). IDAL C.
//
// Solo escucha: no hay ninguna vía para mandar órdenes al FTS desde el companion (ADR-002).
//
// Parámetros: port (UART a 57600 baudios, o el pseudoterminal de fts_sim), frame_timeout_s (sin tramas: FTS no sano).
// Publica:    /drone/fts/status (R-11) a 5 Hz y en cada cambio de estado.

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <memory>
#include <string>

#include "drone_fts/assessment.hpp"
#include "drone_fts/status_frame.hpp"
#include "drone_interfaces/msg/fts_status.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

namespace drone_fts
{

class FtsMonitor : public rclcpp::Node
{
  using Clock = std::chrono::steady_clock;

public:
  FtsMonitor()
  : Node("fts_monitor")
  {
    port_ = declare_parameter<std::string>("port", "/dev/ttyAMA2");
    frame_timeout_s_ = declare_parameter<double>("frame_timeout_s", 1.0);
    pub_ = create_publisher<drone_interfaces::msg::FtsStatus>(
      "/drone/fts/status", rclcpp::QoS(1).reliable());
    read_timer_ = create_wall_timer(20ms, [this]() {read_port();});
    publish_timer_ = create_wall_timer(200ms, [this]() {publish();});
    RCLCPP_INFO(get_logger(), "fts_monitor listo en %s.", port_.c_str());
  }

  ~FtsMonitor() override {close_port();}

private:
  void open_port()
  {
    fd_ = open(port_.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      return;
    }
    termios t{};
    if (tcgetattr(fd_, &t) == 0) {
      cfmakeraw(&t);
      cfsetispeed(&t, B57600);
      cfsetospeed(&t, B57600);
      tcsetattr(fd_, TCSANOW, &t);
    }
    tcflush(fd_, TCIFLUSH);   // lo acumulado antes de abrir es antiguo
    parser_ = StatusFrameParser{};
  }

  void close_port()
  {
    if (fd_ >= 0) {
      close(fd_);
      fd_ = -1;
    }
  }

  void read_port()
  {
    if (fd_ < 0) {
      if (Clock::now() - last_open_ < 1s) {
        return;
      }
      last_open_ = Clock::now();
      open_port();
      if (fd_ < 0) {
        return;
      }
    }
    uint8_t buf[256];
    ssize_t n = 0;
    while ((n = read(fd_, buf, sizeof(buf))) > 0) {
      for (ssize_t i = 0; i < n; ++i) {
        if (parser_.push(buf[i])) {
          const FtsState before = status_.state;
          status_ = parser_.status();
          last_frame_ = Clock::now();
          have_frame_ = true;
          if (status_.state != before) {
            publish();
          }
        }
      }
    }
    if (n == 0 || (n < 0 && errno != EAGAIN && errno != EINTR)) {
      if (!receiving()) {
        close_port();   // el otro extremo ya no está: se reintenta cada segundo
      }
    }
  }

  bool receiving() const
  {
    return have_frame_ && std::chrono::duration<double>(Clock::now() - last_frame_).count() <= frame_timeout_s_;
  }

  void publish()
  {
    drone_interfaces::msg::FtsStatus m;
    m.stamp = now();
    m.receiving = receiving();
    m.reason = unhealthy_reason(m.receiving, status_);
    m.healthy = m.reason.empty();
    m.state = static_cast<uint8_t>(status_.state);
    m.cause = static_cast<uint8_t>(status_.cause);
    m.link_ok = m.receiving && status_.link_ok;
    m.link_quality = status_.link_quality;
    m.gnss_ok = status_.gnss_ok;
    m.satellites = status_.satellites;
    m.inside = status_.inside;
    m.battery_v = static_cast<float>(status_.battery_mv) * 1e-3f;
    m.test_done = status_.test_done;
    m.volume_hash = status_.volume_hash;
    if (m.reason != last_reason_) {
      last_reason_ = m.reason;
      if (m.healthy) {
        RCLCPP_INFO(get_logger(), "FTS armado y sano.");
      } else {
        RCLCPP_WARN(get_logger(), "FTS no sano: %s.", m.reason.c_str());
      }
    }
    pub_->publish(m);
  }

  std::string port_;
  double frame_timeout_s_{1.0};
  int fd_{-1};
  StatusFrameParser parser_;
  FtsStatus status_{};
  bool have_frame_{false};
  Clock::time_point last_frame_{};
  Clock::time_point last_open_{};
  std::string last_reason_;
  rclcpp::Publisher<drone_interfaces::msg::FtsStatus>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr read_timer_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

}  // namespace drone_fts

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<drone_fts::FtsMonitor>());
  rclcpp::shutdown();
  return 0;
}
