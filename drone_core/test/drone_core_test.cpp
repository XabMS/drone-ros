// Tests de drone_core. Se ejecutan con el directorio test/ como directorio de trabajo.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>

#include "drone_core/energy.hpp"
#include "drone_core/fcu_plan.hpp"
#include "drone_core/geo.hpp"
#include "drone_core/geometry.hpp"
#include "drone_core/mission.hpp"
#include "drone_core/ops_config.hpp"

using namespace drone_core;

namespace
{

bool contains(const std::vector<std::string> & v, const std::string & needle)
{
  for (const auto & s : v) {
    if (s.find(needle) != std::string::npos) {
      return true;
    }
  }
  return false;
}

OpsConfig load_testville()
{
  const OpsLoadResult r = load_ops_config("ops", "testville");
  EXPECT_TRUE(r.ok);
  for (const auto & e : r.errors) {
    ADD_FAILURE() << e;
  }
  return r.config;
}

MissionPlan load_plan(const std::string & id)
{
  const MissionLoadResult r = load_mission("missions", id);
  EXPECT_TRUE(r.ok) << (r.errors.empty() ? "" : r.errors.front());
  return r.plan;
}

}  // namespace

// --- geo -------------------------------------------------------------------

TEST(Geo, HaversineOneDegreeOfLatitude)
{
  EXPECT_NEAR(haversine_m({43.0, 1.0}, {44.0, 1.0}), 111194.9, 0.5);
}

TEST(Geo, ProjectionRoundTrip)
{
  const LocalProjection proj({43.6045, 1.4440});
  double e, n;
  proj.to_local({43.6100, 1.4500}, e, n);
  const LatLon back = proj.to_global(e, n);
  EXPECT_NEAR(back.lat_deg, 43.6100, 1e-10);
  EXPECT_NEAR(back.lon_deg, 1.4500, 1e-10);
  EXPECT_NEAR(std::hypot(e, n), haversine_m({43.6045, 1.4440}, {43.6100, 1.4500}), 1.0);
}

TEST(Geo, ProjectionAcrossAntimeridian)
{
  const LocalProjection proj({0.0, 179.9999});
  double e, n;
  proj.to_local({0.0, -179.9999}, e, n);
  EXPECT_NEAR(e, 22.2, 0.1);
}

TEST(Geo, NedEnuConversion)
{
  const Vec3 enu = ned_to_enu({10.0, 20.0, -5.0});  // 10 m norte, 20 m este, 5 m arriba
  EXPECT_DOUBLE_EQ(enu.x, 20.0);
  EXPECT_DOUBLE_EQ(enu.y, 10.0);
  EXPECT_DOUBLE_EQ(enu.z, 5.0);
  const Vec3 ned = enu_to_ned(enu);
  EXPECT_DOUBLE_EQ(ned.x, 10.0);
  EXPECT_DOUBLE_EQ(ned.y, 20.0);
  EXPECT_DOUBLE_EQ(ned.z, -5.0);
}

TEST(Geo, Validity)
{
  EXPECT_TRUE(is_valid({43.6, 1.44}));
  EXPECT_FALSE(is_valid({91.0, 0.0}));
  EXPECT_FALSE(is_valid({0.0, -181.0}));
  EXPECT_FALSE(is_valid({std::numeric_limits<double>::quiet_NaN(), 0.0}));
}

// --- geometría -------------------------------------------------------------

TEST(Geometry, PointInSquareIncludingBorder)
{
  const Polygon2 sq{{0, 0}, {10, 0}, {10, 10}, {0, 10}};
  EXPECT_TRUE(point_in_polygon({5, 5}, sq));
  EXPECT_TRUE(point_in_polygon({10, 5}, sq));   // borde
  EXPECT_TRUE(point_in_polygon({0, 0}, sq));    // vértice
  EXPECT_FALSE(point_in_polygon({10.01, 5}, sq));
  EXPECT_FALSE(point_in_polygon({5, 5}, Polygon2{{0, 0}, {1, 1}}));  // degenerado
}

TEST(Geometry, ClosedRingEqualsOpenRing)
{
  const Polygon2 open{{0, 0}, {10, 0}, {10, 10}, {0, 10}};
  const Polygon2 closed{{0, 0}, {10, 0}, {10, 10}, {0, 10}, {0, 0}};
  EXPECT_EQ(point_in_polygon({5, 5}, open), point_in_polygon({5, 5}, closed));
  EXPECT_EQ(point_in_polygon({15, 5}, open), point_in_polygon({15, 5}, closed));
}

TEST(Geometry, SegmentsIntersectOrTouch)
{
  EXPECT_TRUE(segments_intersect({0, 0}, {10, 10}, {0, 10}, {10, 0}));
  EXPECT_TRUE(segments_intersect({0, 0}, {5, 5}, {5, 5}, {10, 0}));   // se tocan en un extremo
  EXPECT_FALSE(segments_intersect({0, 0}, {1, 1}, {2, 2}, {3, 0}));
  EXPECT_TRUE(segments_intersect({0, 0}, {4, 0}, {2, 0}, {6, 0}));    // colineales solapados
}

TEST(Geometry, SegmentInsideConcavePolygon)
{
  // Forma de U: el hueco central (x 3..7, y 3..10) está fuera.
  const Polygon2 u{{0, 0}, {10, 0}, {10, 10}, {7, 10}, {7, 3}, {3, 3}, {3, 10}, {0, 10}};
  EXPECT_TRUE(segment_inside_polygon({1, 1}, {9, 1}, u));
  EXPECT_FALSE(segment_inside_polygon({1, 8}, {9, 8}, u));  // cruza el hueco
  EXPECT_FALSE(segment_inside_polygon({1, 1}, {5, 5}, u));  // termina en el hueco
}

TEST(Geometry, SegmentInsideRejectsShortcutThroughReflexVertex)
{
  // Atajo que pasa justo por los vértices del hueco sin corte "propio".
  const Polygon2 u{{0, 0}, {10, 0}, {10, 10}, {7, 10}, {7, 3}, {3, 3}, {3, 10}, {0, 10}};
  EXPECT_FALSE(segment_inside_polygon({3, 10}, {7, 10}, u));
}

TEST(Geometry, SegmentIntersectsPolygon)
{
  const Polygon2 sq{{0, 0}, {10, 0}, {10, 10}, {0, 10}};
  EXPECT_TRUE(segment_intersects_polygon({-5, 5}, {15, 5}, sq));  // lo atraviesa sin extremos dentro
  EXPECT_TRUE(segment_intersects_polygon({5, 5}, {20, 20}, sq));
  EXPECT_FALSE(segment_intersects_polygon({-5, -5}, {-1, 20}, sq));
}

TEST(Geometry, CircleInsidePolygon)
{
  const Polygon2 sq{{0, 0}, {100, 0}, {100, 100}, {0, 100}};
  EXPECT_TRUE(circle_inside_polygon({50, 50}, 10.0, sq));
  EXPECT_FALSE(circle_inside_polygon({95, 50}, 10.0, sq));
  EXPECT_FALSE(circle_inside_polygon({150, 50}, 1.0, sq));
}

TEST(Geometry, PolylineLength)
{
  EXPECT_NEAR(polyline_length_m({{43.0, 1.0}, {43.0, 1.0}}), 0.0, 1e-9);
  EXPECT_NEAR(polyline_length_m({{43.0, 1.0}, {44.0, 1.0}, {43.0, 1.0}}), 2 * 111194.9, 1.0);
}

// --- configuración por ciudad ----------------------------------------------

TEST(OpsConfig, Crc32KnownVector)
{
  EXPECT_EQ(crc32("123456789"), 0xCBF43926U);
  EXPECT_EQ(crc32(""), 0x00000000U);
}

TEST(OpsConfig, LoadsTestvilleAndIsValid)
{
  const OpsConfig c = load_testville();
  EXPECT_EQ(c.city, "testville");
  EXPECT_EQ(c.version, "test-1");
  EXPECT_EQ(c.drop_zones.size(), 1U);
  EXPECT_EQ(c.no_fly.size(), 1U);
  EXPECT_EQ(c.authorization_zones.size(), 1U);
  EXPECT_EQ(c.authorization_zones[0].authority, "ATC ficticio");
  EXPECT_EQ(c.corridors.size(), 1U);
  EXPECT_EQ(c.emergency_landing.size(), 1U);
  EXPECT_NE(c.ops_hash, 0U);
  EXPECT_NE(c.contingency_hash, 0U);
  ASSERT_NE(c.find_drop_zone("dz_01"), nullptr);
  EXPECT_EQ(c.find_drop_zone("no_existe"), nullptr);
}

TEST(OpsConfig, HashesAreStable)
{
  const OpsConfig a = load_testville();
  const OpsConfig b = load_testville();
  EXPECT_EQ(a.ops_hash, b.ops_hash);
  EXPECT_EQ(a.contingency_hash, b.contingency_hash);
}

TEST(OpsConfig, ContingencyPayloadIsWhatTheFtsStores)
{
  OpsConfig c;
  c.hub_alt_m = 150.0;
  c.contingency_max_alt_m = 150.0;
  c.contingency_volume = {{43.6, -1.5}, {43.7, -1.5}, {43.7, 1.4}, {43.6, -1.5}};   // anillo cerrado
  const std::string p = contingency_payload(c);
  ASSERT_EQ(p.size(), 2U + 4U + 3U * 8U);
  EXPECT_EQ(p[0], 1);
  EXPECT_EQ(p[1], 3);
  EXPECT_EQ(p.substr(2, 4), std::string("\xE0\x93\x04\x00", 4));       // 300000 mm
  EXPECT_EQ(p.substr(6, 4), std::string("\x00\xD5\xFC\x19", 4));       // 436000000
  EXPECT_EQ(p.substr(10, 4), std::string("\x40\x1E\x1B\xFF", 4));      // -15000000

  const uint32_t h = crc32(p);
  c.contingency_volume.pop_back();                                       // el mismo anillo sin cerrar
  EXPECT_EQ(crc32(contingency_payload(c)), h);
  c.contingency_max_alt_m = 151.0;
  EXPECT_NE(crc32(contingency_payload(c)), h);
  c.contingency_max_alt_m = std::numeric_limits<double>::quiet_NaN();    // no válido, pero no debe fallar
  c.contingency_volume.clear();
  EXPECT_EQ(contingency_payload(c).size(), 6U);
}

TEST(OpsConfig, ContingencyVolumeLimits)
{
  const OpsConfig base = load_testville();
  EXPECT_EQ(base.contingency_max_alt_m, 150.0);
  EXPECT_EQ(base.contingency_hash, crc32(contingency_payload(base)));

  OpsConfig c = base;
  c.contingency_max_alt_m = c.max_height_agl_m;
  EXPECT_TRUE(contains(validate_ops_config(c), "max_alt_m del volumen de contingencia"));
  c.contingency_max_alt_m = 501.0;
  EXPECT_TRUE(contains(validate_ops_config(c), "max_alt_m del volumen de contingencia"));

  c = base;
  while (c.contingency_volume.size() <= kMaxContingencyVertices) {
    c.contingency_volume.push_back(c.contingency_volume.back());
  }
  EXPECT_TRUE(contains(validate_ops_config(c), "demasiados vértices"));
}

TEST(OpsConfig, DropZoneHashChangesWithAnyField)
{
  const OpsConfig c = load_testville();
  DropZone dz = *c.find_drop_zone("dz_01");
  const uint32_t h = drop_zone_hash(dz);
  EXPECT_EQ(h, drop_zone_hash(dz));
  dz.radius_m += 1.0;
  EXPECT_NE(h, drop_zone_hash(dz));
}

TEST(OpsConfig, MissingFileMalformedAndUnknownRole)
{
  EXPECT_FALSE(load_ops_config("ops", "no_existe").ok);
  const OpsLoadResult m = load_ops_config("ops", "malformed");
  EXPECT_FALSE(m.ok);
  EXPECT_TRUE(contains(m.errors, "formato"));
  const OpsLoadResult b = load_ops_config("ops", "badrole");
  EXPECT_FALSE(b.ok);
  EXPECT_TRUE(contains(b.errors, "helipuerto"));
}

TEST(OpsConfig, ValidationCatchesInconsistencies)
{
  const OpsConfig base = load_testville();
  EXPECT_TRUE(validate_ops_config(base).empty());

  OpsConfig c = base;
  c.hub = {43.6200, 1.4440};  // fuera del volumen operacional
  EXPECT_TRUE(contains(validate_ops_config(c), "hub está fuera"));

  c = base;
  c.drop_zones[0].center = {43.6143, 1.4500};  // a ~20 m del borde norte con radio 50
  c.drop_zones[0].radius_m = 50.0;
  EXPECT_TRUE(contains(validate_ops_config(c), "no está entera dentro"));

  c = base;
  c.drop_zones[0].radius_m = 0.5;
  EXPECT_TRUE(contains(validate_ops_config(c), "radio"));

  c = base;
  c.drop_zones[0].alt_min_m = 40.0;  // min > max
  EXPECT_TRUE(contains(validate_ops_config(c), "banda"));

  c = base;
  c.drop_zones[0].center = {43.6050, 1.4490};  // dentro de la zona prohibida
  EXPECT_TRUE(contains(validate_ops_config(c), "prohibida"));

  c = base;
  c.contingency_volume = c.operational_volume;
  c.contingency_volume[1].lon_deg -= 0.01;  // un vértice del operacional queda fuera
  EXPECT_TRUE(contains(validate_ops_config(c), "contingencia"));

  c = base;
  c.emergency_landing[0].point = {43.7000, 1.4400};
  EXPECT_TRUE(contains(validate_ops_config(c), "emergencia"));

  c = base;
  c.max_height_agl_m = 150.0;
  EXPECT_TRUE(contains(validate_ops_config(c), "AR-005"));

  c = base;
  c.operational_volume.resize(2);
  EXPECT_TRUE(contains(validate_ops_config(c), "Volumen operacional"));

  c = base;
  c.drop_zones.clear();
  EXPECT_TRUE(contains(validate_ops_config(c), "No hay zonas"));
}

// --- misiones --------------------------------------------------------------

TEST(Mission, GoodMissionIsValid)
{
  const OpsConfig c = load_testville();
  const MissionValidation v = validate_mission(load_plan("good"), c);
  EXPECT_TRUE(v.ok);
  for (const auto & e : v.errors) {
    ADD_FAILURE() << e;
  }
  EXPECT_TRUE(v.warnings.empty());
  ASSERT_EQ(v.legs.size(), 3U);  // hub, waypoint, zona de suelta
  EXPECT_EQ(v.drop_zone.id, "dz_01");
  EXPECT_GT(v.total_m, v.outbound_m);
  EXPECT_NEAR(v.outbound_m, 389.2 + 520.0, 30.0);
}

TEST(Mission, RouteThroughNoFlyIsRejected)
{
  const MissionValidation v = validate_mission(load_plan("through_nofly"), load_testville());
  EXPECT_FALSE(v.ok);
  EXPECT_TRUE(contains(v.errors, "nf_hospital"));
}

TEST(Mission, RouteThroughAuthorizationZoneOnlyWarns)
{
  const MissionValidation v = validate_mission(load_plan("through_ctr"), load_testville());
  EXPECT_TRUE(v.ok);
  EXPECT_TRUE(contains(v.warnings, "ctr_test"));
}

TEST(Mission, ParameterChecks)
{
  const OpsConfig c = load_testville();
  const MissionPlan base = load_plan("good");

  MissionPlan p = base;
  p.city = "donostia";
  EXPECT_TRUE(contains(validate_mission(p, c).errors, "donostia"));

  p = base;
  p.payload_kg = 1.5;
  EXPECT_TRUE(contains(validate_mission(p, c).errors, "AR-001"));

  p = base;
  p.cruise_alt_m = 130.0;
  EXPECT_TRUE(contains(validate_mission(p, c).errors, "AR-005"));

  p = base;
  p.drop_zone_id = "dz_99";
  EXPECT_TRUE(contains(validate_mission(p, c).errors, "dz_99"));

  p = base;
  p.route.push_back({std::numeric_limits<double>::quiet_NaN(), 1.44});
  EXPECT_TRUE(contains(validate_mission(p, c).errors, "no válidas"));

  p = base;
  p.route = {{43.6200, 1.4440}};  // fuera del volumen operacional
  EXPECT_TRUE(contains(validate_mission(p, c).errors, "sale del volumen"));
}

TEST(Mission, RouteLongerThanLimitIsRejected)
{
  OpsConfig c = load_testville();
  c.max_route_m = 1000.0;
  EXPECT_TRUE(contains(validate_mission(load_plan("good"), c).errors, "supera"));
}

TEST(Mission, ReturnLegIsCheckedToo)
{
  // Zona prohibida justo en la diagonal de vuelta zona de suelta -> hub.
  OpsConfig c = load_testville();
  c.no_fly[0].polygon = {{43.6070, 1.4465}, {43.6070, 1.4475}, {43.6078, 1.4475}, {43.6078, 1.4465}};
  const MissionValidation v = validate_mission(load_plan("good"), c);
  EXPECT_TRUE(contains(v.errors, "tramo de vuelta"));
}

TEST(Mission, MissingFile)
{
  const MissionLoadResult r = load_mission("missions", "no_existe");
  EXPECT_FALSE(r.ok);
  EXPECT_FALSE(r.errors.empty());
}

// --- caminos de error adicionales (cobertura de sentencias al 100 %) ---------

TEST(Geo, ProjectionWrapsNegativeLongitudeDifference)
{
  const LocalProjection proj({0.0, -179.9999});
  double e, n;
  proj.to_local({0.0, 179.9999}, e, n);
  EXPECT_NEAR(e, -22.2, 0.1);
}

TEST(Geometry, PolylineOfOnePointHasZeroLength)
{
  EXPECT_DOUBLE_EQ(polyline_length_m({{43.0, 1.0}}), 0.0);
  EXPECT_DOUBLE_EQ(polyline_length_m({}), 0.0);
}

TEST(OpsConfig, GeojsonReferenceProblems)
{
  const OpsLoadResult a = load_ops_config("ops", "nogeojson");
  EXPECT_FALSE(a.ok);
  EXPECT_TRUE(contains(a.errors, "geojson"));
  const OpsLoadResult b = load_ops_config("ops", "missinggj");
  EXPECT_FALSE(b.ok);
  EXPECT_TRUE(contains(b.errors, "no_existe.geojson"));
  const OpsLoadResult c = load_ops_config("ops", "nofeatures");
  EXPECT_FALSE(c.ok);
  EXPECT_TRUE(contains(c.errors, "features"));
}

TEST(OpsConfig, LoadByFullPathWithoutDirectory)
{
  // Ruta sin '/': el GeoJSON se busca en el directorio actual.
  EXPECT_FALSE(load_ops_config(std::string("testville.yaml")).ok);
}

TEST(OpsConfig, GroundSpeedPlusGustStaysWithinTheSoraLimit)
{
  OpsConfig c = load_testville();
  EXPECT_DOUBLE_EQ(c.max_ground_speed_mps, 12.0);
  c.max_ground_speed_mps = 14.0;
  EXPECT_FALSE(contains(validate_ops_config(c), "SR-FMS-011-D"));
  for (const double bad : {0.0, -1.0, 14.1, std::numeric_limits<double>::quiet_NaN()}) {
    c.max_ground_speed_mps = bad;
    EXPECT_TRUE(contains(validate_ops_config(c), "SR-FMS-011-D")) << bad;
  }
}

TEST(OpsConfig, CruiseSpeedCannotExceedTheLimit)
{
  OpsConfig c = load_testville();
  c.cruise_speed_mps = c.max_ground_speed_mps;
  EXPECT_FALSE(contains(validate_ops_config(c), "cruise_speed_mps"));
  for (const double bad : {0.0, -5.0, c.max_ground_speed_mps + 0.1, std::numeric_limits<double>::quiet_NaN()}) {
    c.cruise_speed_mps = bad;
    EXPECT_TRUE(contains(validate_ops_config(c), "cruise_speed_mps")) << bad;
  }
}

TEST(OpsConfig, MoreValidationBranches)
{
  const OpsConfig base = load_testville();

  OpsConfig c = base;
  c.city.clear();
  c.hub = {std::numeric_limits<double>::quiet_NaN(), 1.44};
  c.max_route_m = 0.0;
  auto e = validate_ops_config(c);
  EXPECT_TRUE(contains(e, "Ciudad vacía"));
  EXPECT_TRUE(contains(e, "Hub no válido"));
  EXPECT_TRUE(contains(e, "max_route_m"));

  c = base;
  c.contingency_volume.clear();
  EXPECT_TRUE(contains(validate_ops_config(c), "contingencia ausente"));

  c = base;
  c.drop_zones[0].id.clear();
  EXPECT_TRUE(contains(validate_ops_config(c), "sin id"));

  c = base;
  c.drop_zones[0].center = {std::numeric_limits<double>::quiet_NaN(), 1.45};
  EXPECT_TRUE(contains(validate_ops_config(c), "centro no válido"));

  c = base;
  c.no_fly[0].polygon.resize(2);
  EXPECT_TRUE(contains(validate_ops_config(c), "no válida"));

  c = base;
  c.no_fly[0].polygon = {{43.6040, 1.4430}, {43.6040, 1.4450}, {43.6050, 1.4450}, {43.6050, 1.4430}};
  EXPECT_TRUE(contains(validate_ops_config(c), "hub está dentro"));
}

TEST(Mission, MissionWithoutRouteGoesStraightToDropZone)
{
  const MissionValidation v = validate_mission(load_plan("noroute"), load_testville());
  EXPECT_TRUE(v.ok);
  EXPECT_EQ(v.legs.size(), 2U);
}

TEST(OpsConfig, PolygonWithNonFiniteVertexIsInvalid)
{
  OpsConfig c = load_testville();
  c.operational_volume[2].lat_deg = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(contains(validate_ops_config(c), "Volumen operacional"));
}

// ---------------------------------------------------------------- fcu_plan (SR-MSN-003)

namespace
{

FcuPlan build_good_plan(const OpsConfig & cfg)
{
  const MissionPlan m = load_plan("good");
  const MissionValidation v = validate_mission(m, cfg);
  EXPECT_TRUE(v.ok);
  return build_fcu_plan(m, v, cfg);
}

const FcuParam & param(const FcuPlan & p, const std::string & name)
{
  for (const FcuParam & q : p.params) {
    if (q.name == name) {
      return q;
    }
  }
  ADD_FAILURE() << "falta " << name;
  return p.params.front();
}

}  // namespace

TEST(FcuPlan, FencesAreTheOperationalVolumeAndEveryNoFlyZoneWithoutRepeatedVertex)
{
  const OpsConfig cfg = load_testville();
  const FcuPlan p = build_good_plan(cfg);
  ASSERT_EQ(p.fences.size(), 1U + cfg.no_fly.size());
  EXPECT_TRUE(p.fences[0].inclusion);
  EXPECT_FALSE(p.fences[1].inclusion);
  EXPECT_EQ(p.fences[0].vertices.size(), 4U);
  EXPECT_EQ(p.fences[1].vertices.size(), 4U);
  EXPECT_DOUBLE_EQ(p.fences[0].vertices[0].lat_deg, cfg.operational_volume[0].lat_deg);
}

TEST(FcuPlan, MissionFollowsTheApprovedRouteAndReturnsWithoutDropCommand)
{
  const OpsConfig cfg = load_testville();
  const FcuPlan p = build_good_plan(cfg);
  ASSERT_EQ(p.mission.size(), 5U);
  const uint16_t expected[] = {mav_cmd::kTakeoff, mav_cmd::kWaypoint, mav_cmd::kWaypoint, mav_cmd::kWaypoint,
    mav_cmd::kReturnToLaunch};
  for (std::size_t i = 0; i < p.mission.size(); ++i) {
    EXPECT_EQ(p.mission[i].command, expected[i]) << i;
  }
  const DropZone & dz = cfg.drop_zones[0];
  EXPECT_DOUBLE_EQ(p.mission[1].pos.lat_deg, 43.6080);
  EXPECT_DOUBLE_EQ(p.mission[2].alt_rel_m, 60.0);
  EXPECT_DOUBLE_EQ(p.mission[3].pos.lat_deg, dz.center.lat_deg);
  EXPECT_DOUBLE_EQ(p.mission[3].alt_rel_m, 22.5);
}

TEST(FcuPlan, ParametersCarryTheDropZoneAndTheContainmentActions)
{
  const OpsConfig cfg = load_testville();
  const FcuPlan p = build_good_plan(cfg);
  const DropZone & dz = cfg.drop_zones[0];
  EXPECT_EQ(param(p, "DG_ENABLE").int_value, 1);
  EXPECT_EQ(param(p, "DG_ZONE_HASH").int_value, static_cast<int32_t>(drop_zone_hash(dz)));
  EXPECT_NEAR(param(p, "DG_LAT_E7").int_value * 1e-7, dz.center.lat_deg, 1e-7);
  EXPECT_NEAR(param(p, "DG_LON_E7").int_value * 1e-7, dz.center.lon_deg, 1e-7);
  EXPECT_DOUBLE_EQ(param(p, "DG_RADIUS").real_value, dz.radius_m);
  EXPECT_DOUBLE_EQ(param(p, "DG_ALT_MIN").real_value, dz.alt_min_m);
  EXPECT_DOUBLE_EQ(param(p, "DG_ALT_MAX").real_value, dz.alt_max_m);
  EXPECT_EQ(param(p, "GF_ACTION").int_value, 3);
  EXPECT_FALSE(param(p, "GF_MAX_VER_DIST").is_int);
  EXPECT_DOUBLE_EQ(param(p, "GF_MAX_VER_DIST").real_value, 120.0);
  EXPECT_DOUBLE_EQ(param(p, "MPC_XY_VEL_MAX").real_value, 12.0);
  EXPECT_DOUBLE_EQ(param(p, "MPC_XY_CRUISE").real_value, 11.0);
  EXPECT_LT(param(p, "MPC_XY_VEL_ALL").real_value, 0.0);
  EXPECT_EQ(param(p, "NAV_DLL_ACT").int_value, 2);
  EXPECT_EQ(param(p, "COM_LOW_BAT_ACT").int_value, 3);
  EXPECT_EQ(param(p, "COM_RCL_EXCEPT").int_value, 3);
}

TEST(FcuPlan, HashIsStableAndChangesWithFenceRouteAndParameters)
{
  const OpsConfig cfg = load_testville();
  const uint32_t h = build_good_plan(cfg).hash;
  EXPECT_NE(h, 0U);
  EXPECT_EQ(build_good_plan(cfg).hash, h);

  OpsConfig c = cfg;
  c.operational_volume[1].lat_deg += 1e-6;
  EXPECT_NE(build_good_plan(c).hash, h);
  c = cfg;
  c.max_height_agl_m = 110.0;
  EXPECT_NE(build_good_plan(c).hash, h);
  c = cfg;
  c.max_ground_speed_mps = 10.0;
  EXPECT_NE(build_good_plan(c).hash, h);
  MissionPlan m = load_plan("good");
  m.route[0].lon_deg += 1e-6;
  EXPECT_NE(build_fcu_plan(m, validate_mission(m, cfg), cfg).hash, h);
}

// --- energía y viento ------------------------------------------------------

namespace
{

EnergyPlan straight_plan(double radius_m)
{
  const LatLon hub{43.6, 1.44};
  return EnergyPlan{{hub, LocalProjection(hub).to_global(0.0, radius_m)}, 60.0, 22.5, 1.0, 12.0, true};
}

}  // namespace

// Contraste con datos ajenos al modelo: 18 min de Holybro (DOC-08) y banco del SunnySky X2216 KV950 con APC 10x4.7 a 14,8 V
TEST(Energy, HoverPowerAgreesWithPublishedData)
{
  const EnergyModel m;
  EXPECT_NEAR(power_w(m, 1.55, 0.0) * 18.0 / 60.0, 61.0, 2.0);           // Wh: menos que los 74 de la batería
  EXPECT_NEAR(power_w(m, 2.0, 0.0) - m.aux_w, 4.0 * 68.1, 0.05 * 272.0);   // 500 g por motor
  EXPECT_NEAR(power_w(m, 3.0, 0.0) - m.aux_w, 4.0 * 125.0, 0.05 * 500.0);  // 750 g por motor, interpolado
}

TEST(Energy, PowerDependsOnMassAndAirspeed)
{
  const EnergyModel m;
  EXPECT_GT(power_w(m, 3.0, 0.0), power_w(m, 2.0, 0.0));
  EXPECT_LT(power_w(m, 3.0, 8.0), power_w(m, 3.0, 0.0));    // menos potencia inducida al avanzar
  EXPECT_GT(power_w(m, 3.0, 20.0), 1.5 * power_w(m, 3.0, 12.0));
}

TEST(Energy, HeadwindCostsMoreThanTailwind)
{
  const EnergyModel m;
  const LatLon a{43.6, 1.44};
  const LatLon north = LocalProjection(a).to_global(0.0, 1000.0);
  const double calm = leg_energy_wh(m, a, north, 12.0, 3.0, Wind{});
  EXPECT_GT(leg_energy_wh(m, a, north, 12.0, 3.0, Wind{8.0, 0.0}), 1.5 * calm);    // del norte: en contra
  EXPECT_LT(leg_energy_wh(m, a, north, 12.0, 3.0, Wind{8.0, 180.0}), 1.1 * calm);  // del sur: a favor
  EXPECT_NEAR(leg_energy_wh(m, a, north, 12.0, 3.0, Wind{8.0, 90.0}), leg_energy_wh(m, a, north, 12.0, 3.0, Wind{8.0, 270.0}), 1e-6);
  EXPECT_DOUBLE_EQ(leg_energy_wh(m, a, a, 12.0, 3.0, Wind{8.0, 0.0}), 0.0);
}

TEST(Energy, WorstWindIsAtLeastAsBadAsAnyOther)
{
  const EnergyModel m;
  const EnergyPlan p = straight_plan(1500.0);
  const double worst = mission_energy_wh(m, p, worst_wind_for_mission(m, p, 8.0));
  for (int deg = 0; deg < 360; deg += 30) {
    EXPECT_GE(worst + 1e-9, mission_energy_wh(m, p, Wind{8.0, static_cast<double>(deg)}));
  }
  EXPECT_GT(worst, mission_energy_wh(m, p, Wind{}));
  // Para volver, el peor viento es de cara: viene del sur si el hub está al sur
  EXPECT_NEAR(worst_wind_for_return(p, p.legs.back(), 8.0).from_deg, 180.0, 0.1);
}

TEST(Energy, ReturnFromTheZoneIsPartOfTheMission)
{
  const EnergyModel m;
  const EnergyPlan p = straight_plan(1500.0);
  const double back = return_energy_wh(m, p, p.legs.back(), p.drop_alt_m, 3.0, Wind{});
  EXPECT_GT(mission_energy_wh(m, p, Wind{}), 2.0 * leg_energy_wh(m, p.legs[0], p.legs[1], 12.0, 3.0, Wind{}));
  EXPECT_LT(back, mission_energy_wh(m, p, Wind{}));
  EnergyPlan dropped = p;
  dropped.return_with_payload = false;
  EXPECT_LT(mission_energy_wh(m, dropped, Wind{}), mission_energy_wh(m, p, Wind{}));
  EXPECT_LT(return_energy_wh(m, p, p.legs.back(), p.drop_alt_m, 2.0, Wind{}), back);   // sin carga gasta menos
  // Por encima de la altura de regreso no hay que subir
  EXPECT_NEAR(return_energy_wh(m, p, p.legs.front(), 80.0, 2.0, Wind{}), vertical_energy_wh(m, -80.0, 2.0, 0.0), 1e-9);
}

TEST(Energy, ReturnMarginIsHoverTime)
{
  EnergyModel m;
  EXPECT_NEAR(return_margin_wh(m, 3.0, 0.0), power_w(m, 3.0, 0.0) * m.return_margin_s / 3600.0, 1e-9);
  EXPECT_GT(return_margin_wh(m, 3.0, 0.0), 2.8);   // lo que faltaba en la simulación de batería justa
  m.return_margin_s = -1.0;
  EXPECT_EQ(validate_energy_model(m).size(), 1U);
}

TEST(Energy, InvalidModelIsReported)
{
  EXPECT_TRUE(validate_energy_model(EnergyModel{}).empty());
  EnergyModel m;
  m.efficiency = 0.0;
  m.battery_wh = -1.0;
  m.reserve = 0.1;
  m.aux_w = -1.0;
  EXPECT_EQ(validate_energy_model(m).size(), 4U);
}

TEST(WindMonitor, LimitsOfAr004WithMargin)
{
  WindMonitor w(1.0);
  EXPECT_FALSE(w.exceeded());                 // sin datos no hay viento excesivo
  EXPECT_DOUBLE_EQ(w.sustained().speed_mps, 0.0);
  w.update(-8.0, 0.0, 0.0);                   // el aire va hacia el sur: viene del norte
  EXPECT_NEAR(w.sustained().from_deg, 0.0, 1e-9);
  EXPECT_FALSE(w.exceeded());
  w.update(-11.5, 0.0, 1.0);                  // ráfaga dentro del margen
  EXPECT_FALSE(w.exceeded());
  w.update(-12.5, 0.0, 2.0);
  EXPECT_TRUE(w.exceeded());
  w.update(std::nan(""), 0.0, 3.0);           // dato no válido: se ignora
  EXPECT_NEAR(w.instant_mps(), 12.5, 1e-9);
  w.reset();
  for (int t = 0; t < 60; ++t) {
    w.update(0.0, -9.5, t);                   // sostenido por encima de 8 + 1, sin llegar a ráfaga
  }
  EXPECT_NEAR(w.sustained().from_deg, 90.0, 1e-6);
  EXPECT_TRUE(w.exceeded());
}
