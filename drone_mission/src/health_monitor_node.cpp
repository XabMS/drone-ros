// health_monitor — vigila los nodos del companion y ordena el regreso si mission_manager cae en vuelo.
//
// Va en un proceso separado de mission_manager (SR-MSN-013-D). La lógica está en drone_mission/health_watch.hpp.
//
// Parámetros: nodes (nodos vigilados), watch_fts (vigila también fts_monitor), node_timeout_s, startup_grace_s, mission_timeout_s,
//              resend_s, status_timeout_s.
// Publica:    /drone/health/status (R-04) a 1 Hz y /fmu/in/vehicle_command (solo NAV_RETURN_TO_LAUNCH).
// Vigila:     la llegada de los mensajes periódicos de cada nodo; los avisos al piloto los da pilot_confirm_bridge.

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "drone_interfaces/msg/active_config.hpp"
#include "drone_interfaces/msg/fcu_load_status.hpp"
#include "drone_interfaces/msg/fts_status.hpp"
#include "drone_interfaces/msg/health_status.hpp"
#include "drone_interfaces/msg/mission_state.hpp"
#include "drone_interfaces/msg/node_health.hpp"
#include "drone_interfaces/msg/payload_state.hpp"
#include "drone_mission/health_watch.hpp"
#include "px4_msgs/msg/vehicle_command.hpp"
#include "px4_msgs/msg/vehicle_land_detected.hpp"
#include "px4_msgs/msg/vehicle_status.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

namespace drone_mission
{

/** Reloj monótono: un ajuste de hora en vuelo no debe parecer la caída de un nodo. */
double steady_s()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

class HealthMonitor : public rclcpp::Node
{
public:
  HealthMonitor()
  : Node("health_monitor"),
    watch_(
      read_nodes(),
      declare_parameter<double>("node_timeout_s", 3.0),
      declare_parameter<double>("startup_grace_s", 10.0), steady_s()),
    guard_(read_guard_params())
  {
    status_timeout_s_ = declare_parameter<double>("status_timeout_s", 1.0);
    const auto t_status = declare_parameter<std::string>("topic_vehicle_status", "/fmu/out/vehicle_status_v1");
    const auto t_land = declare_parameter<std::string>("topic_land_detected", "/fmu/out/vehicle_land_detected");

    // Sin TRANSIENT_LOCAL: un mensaje guardado de un nodo ya caído no cuenta como actividad
    const auto qos = rclcpp::QoS(1).reliable();
    mission_sub_ = create_subscription<drone_interfaces::msg::MissionState>(
      "/drone/mission/state", qos, [this](const drone_interfaces::msg::MissionState & m) {
        watch_.beat("mission_manager", steady_s());
        if (m.state <= static_cast<uint8_t>(State::COMPLETED)) {
          guard_.on_mission_state(static_cast<State>(m.state), steady_s());
        }
      });
    config_sub_ = create_subscription<drone_interfaces::msg::ActiveConfig>(
      "/drone/config/active", qos,
      [this](const drone_interfaces::msg::ActiveConfig &) {watch_.beat("config_manager", steady_s());});
    payload_sub_ = create_subscription<drone_interfaces::msg::PayloadState>(
      "/drone/payload/state", qos,
      [this](const drone_interfaces::msg::PayloadState &) {watch_.beat("payload_manager", steady_s());});
    loader_sub_ = create_subscription<drone_interfaces::msg::FcuLoadStatus>(
      "/drone/fcu/load_status", qos,
      [this](const drone_interfaces::msg::FcuLoadStatus &) {watch_.beat("fcu_loader", steady_s());});
    fts_sub_ = create_subscription<drone_interfaces::msg::FtsStatus>(
      "/drone/fts/status", qos, [this](const drone_interfaces::msg::FtsStatus & m) {
        watch_.beat("fts_monitor", steady_s());
        fts_ = m;
        fts_rx_s_ = steady_s();
      });
    beat_sub_ = create_subscription<drone_interfaces::msg::NodeHealth>(
      "/drone/health/beat", qos,
      [this](const drone_interfaces::msg::NodeHealth & m) {watch_.beat(m.name, steady_s());});

    const auto px4_qos = rclcpp::QoS(1).best_effort().transient_local();
    status_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
      t_status, px4_qos, [this](const px4_msgs::msg::VehicleStatus & m) {status_ = m; status_rx_s_ = steady_s();});
    land_sub_ = create_subscription<px4_msgs::msg::VehicleLandDetected>(
      t_land, px4_qos, [this](const px4_msgs::msg::VehicleLandDetected & m) {landed_ = m.landed;});

    cmd_pub_ = create_publisher<px4_msgs::msg::VehicleCommand>(
      "/fmu/in/vehicle_command", rclcpp::QoS(1).best_effort().transient_local());
    health_pub_ = create_publisher<drone_interfaces::msg::HealthStatus>("/drone/health/status", qos);
    guard_timer_ = create_wall_timer(100ms, [this]() {step();});
    health_timer_ = create_wall_timer(1s, [this]() {publish_health();});
    RCLCPP_INFO(get_logger(), "health_monitor listo.");
  }

private:
  std::vector<std::string> read_nodes()
  {
    auto nodes = declare_parameter<std::vector<std::string>>(
      "nodes", {"mission_manager", "config_manager", "payload_manager", "pilot_confirm_bridge", "fcu_loader"});
    if (declare_parameter<bool>("watch_fts", false)) {
      nodes.push_back("fts_monitor");
    }
    return nodes;
  }

  /** Estado del FTS en HealthStatus. Sin datos recientes es desconocido, salvo el disparo, que queda enclavado. */
  uint8_t fts_state() const
  {
    using drone_interfaces::msg::FtsStatus;
    using drone_interfaces::msg::HealthStatus;
    if (fts_rx_s_ <= 0.0) {
      return HealthStatus::FTS_UNKNOWN;
    }
    if (fts_.state != FtsStatus::STATE_TRIGGERED && !(fts_.receiving && steady_s() - fts_rx_s_ < status_timeout_s_)) {
      return HealthStatus::FTS_UNKNOWN;
    }
    return static_cast<uint8_t>(fts_.state + 1);   // HealthStatus reserva el 0 para desconocido
  }

  ReturnGuardParams read_guard_params()
  {
    ReturnGuardParams p;
    p.mission_timeout_s = declare_parameter<double>("mission_timeout_s", p.mission_timeout_s);
    p.resend_s = declare_parameter<double>("resend_s", p.resend_s);
    return p;
  }

  void step()
  {
    const double now = steady_s();
    VehicleInputs in;
    in.status_valid = status_rx_s_ > 0.0 && now - status_rx_s_ < status_timeout_s_;
    in.armed = status_.arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    in.nav_state = status_.nav_state;
    in.landed = landed_;
    if (!guard_.step(in, now)) {
      return;
    }
    RCLCPP_ERROR(get_logger(), "mission_manager inactivo en vuelo: se ordena el regreso a PX4.");
    px4_msgs::msg::VehicleCommand v{};
    v.command = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH;
    v.target_system = 1;
    v.target_component = 1;
    v.source_system = 1;
    v.source_component = 191;  // companion (DOC-06 §4)
    v.from_external = true;
    v.timestamp = static_cast<uint64_t>(this->now().nanoseconds() / 1000);
    cmd_pub_->publish(v);
    publish_health();
  }

  void publish_health()
  {
    drone_interfaces::msg::HealthStatus m;
    m.stamp = this->now();
    for (const NodeStatus & n : watch_.status(steady_s())) {
      drone_interfaces::msg::NodeHealth h;
      h.name = n.name;
      h.heartbeat_age_s = static_cast<float>(n.age_s);
      h.healthy = n.healthy;
      m.nodes.push_back(h);
    }
    m.fts_state = fts_state();
    m.fts_healthy = fts_.healthy && m.fts_state == drone_interfaces::msg::HealthStatus::FTS_ARMED;
    m.return_ordered = guard_.return_ordered();
    health_pub_->publish(m);
  }

  NodeWatch watch_;
  ReturnGuard guard_;
  double status_timeout_s_{1.0};
  px4_msgs::msg::VehicleStatus status_{};
  double status_rx_s_{0.0};
  bool landed_{false};
  drone_interfaces::msg::FtsStatus fts_{};
  double fts_rx_s_{0.0};

  rclcpp::Subscription<drone_interfaces::msg::MissionState>::SharedPtr mission_sub_;
  rclcpp::Subscription<drone_interfaces::msg::ActiveConfig>::SharedPtr config_sub_;
  rclcpp::Subscription<drone_interfaces::msg::PayloadState>::SharedPtr payload_sub_;
  rclcpp::Subscription<drone_interfaces::msg::FcuLoadStatus>::SharedPtr loader_sub_;
  rclcpp::Subscription<drone_interfaces::msg::FtsStatus>::SharedPtr fts_sub_;
  rclcpp::Subscription<drone_interfaces::msg::NodeHealth>::SharedPtr beat_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_sub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr cmd_pub_;
  rclcpp::Publisher<drone_interfaces::msg::HealthStatus>::SharedPtr health_pub_;
  rclcpp::TimerBase::SharedPtr guard_timer_;
  rclcpp::TimerBase::SharedPtr health_timer_;
};

}  // namespace drone_mission

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<drone_mission::HealthMonitor>());
  rclcpp::shutdown();
  return 0;
}
