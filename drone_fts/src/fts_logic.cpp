#include "drone_fts/fts_logic.hpp"

namespace drone_fts
{

bool FtsLogic::Hold::update(bool now_active, uint32_t now_ms, uint32_t hold_ms)
{
  if (!now_active) {
    active = false;
    return false;
  }
  if (!active) {
    active = true;
    since_ms = now_ms;
  }
  return now_ms - since_ms >= hold_ms;   // la resta sin signo es correcta aunque el contador dé la vuelta
}

FtsLogic::FtsLogic(const FtsParams & params, const Volume & volume)
: p_(params), volume_(&volume), volume_ok_(volume.intact())
{
}

bool FtsLogic::ready_to_arm() const
{
  return test_done_ && battery_ok_ && gnss_ok_ && volume_ok_ && inside_;
}

void FtsLogic::on_switches(Switch arm, Switch fire, uint32_t now_ms)
{
  if (rc_seen_ && now_ms - last_rc_ms_ > p_.rc_gap_ms) {
    arm_on_.active = false;
    arm_off_.active = false;
    fire_on_.active = false;
  }
  rc_seen_ = true;
  last_rc_ms_ = now_ms;
  link_ok_ = true;

  const bool arm_held = arm_on_.update(arm == Switch::HIGH, now_ms, p_.hold_ms);
  const bool disarm_held = arm_off_.update(arm == Switch::LOW, now_ms, p_.hold_ms);
  const bool fire_held = fire_on_.update(fire == Switch::HIGH, now_ms, p_.hold_ms);

  if (cut()) {
    return;
  }
  if (disarm_held) {
    armed_ = false;
    test_done_ = test_done_ || fire_held;
  } else if (!armed_) {
    armed_ = arm_held && fire == Switch::LOW && ready_to_arm();
  } else if (arm == Switch::HIGH && fire_held) {
    cause_ = Cause::PILOT;
  }
}

void FtsLogic::on_gnss(const GnssFix & fix, uint32_t now_ms)
{
  fix_ = fix;
  if (fix.fix_type != 3 || fix.satellites < p_.min_satellites || fix.hacc_mm > p_.max_hacc_mm) {
    return;   // no cuenta ni como dentro ni como fuera; si se alarga, tick() da el GNSS por perdido
  }
  if (now_ms - last_valid_fix_ms_ > p_.gnss_timeout_ms) {
    outside_ = 0;
  }
  last_valid_fix_ms_ = now_ms;
  gnss_ok_ = true;
  inside_ = volume_->contains(fix.lat_e7, fix.lon_e7, fix.alt_amsl_mm);
  if (inside_ || !armed_ || !volume_ok_) {
    outside_ = 0;
    return;
  }
  ++outside_;
  if (outside_ < p_.outside_count || cut()) {
    return;
  }
  // Una memoria corrompida desde la última comprobación también daría «fuera»: se confirma antes de cortar
  volume_ok_ = volume_->intact();
  if (volume_ok_) {
    cause_ = Cause::VOLUME;
  }
}

void FtsLogic::on_battery(uint16_t millivolts, uint32_t now_ms)
{
  battery_mv_ = millivolts;
  last_battery_ms_ = now_ms;
  battery_ok_ = millivolts >= p_.min_battery_mv;
}

void FtsLogic::tick(uint32_t now_ms)
{
  if (now_ms - last_rc_ms_ > p_.link_timeout_ms) {
    link_ok_ = false;
  }
  if (now_ms - last_valid_fix_ms_ > p_.gnss_timeout_ms) {
    gnss_ok_ = false;
    outside_ = 0;
  }
  if (now_ms - last_battery_ms_ > p_.battery_timeout_ms) {
    battery_ok_ = false;
  }
  if (now_ms - last_volume_check_ms_ >= p_.volume_check_ms) {
    last_volume_check_ms_ = now_ms;
    volume_ok_ = volume_->intact();
  }
}

FtsStatus FtsLogic::status() const
{
  FtsStatus s;
  if (cut()) {
    s.state = FtsState::TRIGGERED;
  } else if (!volume_ok_ || !battery_ok_) {
    s.state = FtsState::FAULT;
  } else {
    s.state = armed_ ? FtsState::ARMED : FtsState::DISARMED;
  }
  s.cause = cause_;
  s.fix_type = fix_.fix_type;
  s.satellites = fix_.satellites;
  s.inside = inside_;
  s.battery_mv = battery_mv_;
  s.link_quality = link_ok_ ? link_quality_ : static_cast<uint8_t>(0);
  s.test_done = test_done_;
  s.link_ok = link_ok_;
  s.gnss_ok = gnss_ok_;
  s.battery_ok = battery_ok_;
  s.volume_ok = volume_ok_;
  s.armed = armed_;
  s.volume_hash = volume_->hash();
  return s;
}

}  // namespace drone_fts
