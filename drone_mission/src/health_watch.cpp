#include "drone_mission/health_watch.hpp"

namespace drone_mission
{

NodeWatch::NodeWatch(
  const std::vector<std::string> & names, double timeout_s, double startup_grace_s, double now_s)
: timeout_s_(timeout_s), startup_grace_s_(startup_grace_s)
{
  for (const auto & n : names) {
    nodes_.push_back(Entry{n, now_s, false});
  }
}

void NodeWatch::beat(const std::string & name, double now_s)
{
  for (auto & n : nodes_) {
    if (n.name == name) {
      n.last_s = now_s;
      n.seen = true;
    }
  }
}

std::vector<NodeStatus> NodeWatch::status(double now_s) const
{
  std::vector<NodeStatus> out;
  for (const auto & n : nodes_) {
    const double age = now_s - n.last_s;
    out.push_back(NodeStatus{n.name, age, age <= (n.seen ? timeout_s_ : startup_grace_s_)});
  }
  return out;
}

ReturnGuard::ReturnGuard(const ReturnGuardParams & params)
: p_(params) {}

void ReturnGuard::on_mission_state(State state, double now_s)
{
  last_state_s_ = now_s;
  const State before = last_state_;
  last_state_ = state;
  switch (state) {
    case State::ARMING:
    case State::TAKEOFF:
    case State::CRUISE:
    case State::APPROACH:
    case State::DROP:
    case State::RETURN:
      in_command_ = true;
      restarted_ = false;
      break;
    case State::PREFLIGHT:
      // De ARMING a PREFLIGHT es un aborto normal en tierra; desde cualquier otra fase, un reinicio del proceso
      if (before == State::ARMING) {
        in_command_ = false;
      }
      restarted_ = in_command_;
      break;
    case State::CONTINGENCY:
    case State::COMPLETED:
      in_command_ = false;
      restarted_ = false;
      break;
  }
}

bool ReturnGuard::step(const VehicleInputs & in, double now_s)
{
  if (!in.status_valid) {
    return false;  // sin saber el modo de PX4 no se ordena nada: podría llevarlo el piloto
  }
  if (!in.armed) {
    phase_ = Phase::WATCHING;
    in_command_ = false;
    restarted_ = false;
    ordered_ = false;
    last_sent_s_ = -1e9;
    return false;
  }
  if (phase_ == Phase::WATCHING) {
    const bool lost = in_command_ && (restarted_ || now_s - last_state_s_ > p_.mission_timeout_s);
    if (!lost || in.landed) {
      return false;
    }
    phase_ = Phase::ORDERING;
  }
  if (phase_ == Phase::DONE) {
    return false;
  }
  switch (in.nav_state) {
    case nav::kAutoLoiter:
    case nav::kAutoMission:
    case nav::kAutoTakeoff:
      break;
    default:               // ya regresa o aterriza, o lo lleva el piloto
      phase_ = Phase::DONE;
      return false;
  }
  if (now_s - last_sent_s_ < p_.resend_s) {
    return false;
  }
  last_sent_s_ = now_s;
  ordered_ = true;
  return true;
}

}  // namespace drone_mission
