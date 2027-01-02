// El volumen que genera drone_core a partir de ops/ y el que usa el FTS dan el mismo resultado, con código distinto
// (SR-FTS-006). Se ejecuta desde la raíz del repositorio.

#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <string>

#include "drone_core/geometry.hpp"
#include "drone_core/ops_config.hpp"
#include "drone_fts/volume.hpp"

class VolumeMatch : public ::testing::TestWithParam<const char *> {};

TEST_P(VolumeMatch, SameHashAndSameAnswer)
{
  const drone_core::OpsLoadResult r = drone_core::load_ops_config("ops", GetParam());
  ASSERT_TRUE(r.ok);
  const std::string bytes = drone_core::contingency_payload(r.config);
  drone_fts::Volume fts;
  ASSERT_TRUE(fts.load(reinterpret_cast<const uint8_t *>(bytes.data()), bytes.size(), r.config.contingency_hash));
  EXPECT_EQ(fts.hash(), r.config.contingency_hash);

  const drone_core::LocalProjection proj(r.config.hub);
  const drone_core::Polygon2 poly = drone_core::project(r.config.contingency_volume, proj);
  double reach = 0.0;
  for (const auto & p : poly) {
    reach = std::fmax(reach, std::fmax(std::fabs(p.x), std::fabs(p.y)));
  }
  std::mt19937 rng(1);
  std::uniform_real_distribution<double> pick(-1.3 * reach, 1.3 * reach);
  int inside = 0;
  for (int i = 0; i < 20000; ++i) {
    const drone_core::Point2 q{pick(rng), pick(rng)};
    const drone_core::LatLon g = proj.to_global(q.x, q.y);
    const bool expected = drone_core::point_in_polygon(q, poly);
    const bool got = fts.contains(static_cast<int32_t>(std::lround(g.lat_deg * 1e7)),
        static_cast<int32_t>(std::lround(g.lon_deg * 1e7)), 0);
    ASSERT_EQ(got, expected) << q.x << " " << q.y;
    inside += expected;
  }
  EXPECT_GT(inside, 1000);
  EXPECT_LT(inside, 19000);
}

INSTANTIATE_TEST_SUITE_P(Cities, VolumeMatch, ::testing::Values("toulouse", "donostia"));
