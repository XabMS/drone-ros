// drone_fcu_plan — imprime en JSON lo que se cargaría en PX4 para una misión (SR-MSN-003). No habla con PX4.
//   drone_fcu_plan <ops_dir> <missions_dir> <mission_id>

#include <cstdio>
#include <iostream>
#include <nlohmann/json.hpp>
#include <string>

#include "drone_core/fcu_plan.hpp"

int main(int argc, char ** argv)
{
  if (argc != 4) {
    std::fprintf(stderr, "uso: %s <ops_dir> <missions_dir> <mission_id>\n", argv[0]);
    return 2;
  }
  const drone_core::MissionLoadResult m = drone_core::load_mission(argv[2], argv[3]);
  if (!m.ok) {
    std::fprintf(stderr, "%s\n", m.errors.front().c_str());
    return 1;
  }
  const drone_core::OpsLoadResult c = drone_core::load_ops_config(argv[1], m.plan.city);
  if (!c.ok) {
    std::fprintf(stderr, "%s\n", c.errors.front().c_str());
    return 1;
  }
  const drone_core::MissionValidation v = drone_core::validate_mission(m.plan, c.config);
  if (!v.ok) {
    std::fprintf(stderr, "%s\n", v.errors.front().c_str());
    return 1;
  }
  const drone_core::FcuPlan p = drone_core::build_fcu_plan(m.plan, v, c.config);

  nlohmann::json j;
  j["mission_id"] = p.mission_id;
  j["plan_hash"] = p.hash;
  j["fences"] = nlohmann::json::array();
  for (const auto & f : p.fences) {
    nlohmann::json vertices = nlohmann::json::array();
    for (const auto & q : f.vertices) {
      vertices.push_back({q.lat_deg, q.lon_deg});
    }
    j["fences"].push_back({{"inclusion", f.inclusion}, {"vertices", vertices}});
  }
  j["mission"] = nlohmann::json::array();
  for (const auto & i : p.mission) {
    j["mission"].push_back({i.command, i.pos.lat_deg, i.pos.lon_deg, i.alt_rel_m});
  }
  for (const auto & q : p.params) {
    if (q.is_int) {
      j["params"][q.name] = q.int_value;
    } else {
      j["params"][q.name] = q.real_value;
    }
  }
  std::cout << j.dump(1) << std::endl;
  return 0;
}
