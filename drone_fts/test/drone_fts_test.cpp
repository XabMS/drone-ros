// Tests basados en requisitos del FTS (SR-FTS-001 a 008) y de sus tres interfaces. El tiempo lo pone cada test.

#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <vector>

#include "drone_fts/assessment.hpp"
#include "drone_fts/crc.hpp"
#include "drone_fts/crsf.hpp"
#include "drone_fts/fts_logic.hpp"
#include "drone_fts/status_frame.hpp"
#include "drone_fts/volume.hpp"

using namespace drone_fts;

namespace
{

constexpr int32_t kLat = 436045000, kLon = 14440000;      // hub
constexpr int32_t kCeiling = 300000;                      // mm AMSL
constexpr int32_t kHalf = 20000;                          // ~222 m en latitud

void put(std::vector<uint8_t> & out, int32_t value)
{
  const auto v = static_cast<uint32_t>(value);
  for (unsigned s = 0; s < 32; s += 8) {
    out.push_back(static_cast<uint8_t>(v >> s));
  }
}

std::vector<uint8_t> volume_bytes(const std::vector<Vertex> & ring, int32_t ceiling = kCeiling)
{
  std::vector<uint8_t> b{1, static_cast<uint8_t>(ring.size())};
  put(b, ceiling);
  for (const Vertex & v : ring) {
    put(b, v.lat_e7);
    put(b, v.lon_e7);
  }
  return b;
}

bool load(Volume & v, const std::vector<uint8_t> & b)
{
  return v.load(b.data(), b.size(), crc32(b.data(), b.size()));
}

const std::vector<Vertex> kSquare{{kLat - kHalf, kLon - kHalf}, {kLat - kHalf, kLon + kHalf},
  {kLat + kHalf, kLon + kHalf}, {kLat + kHalf, kLon - kHalf}};

/** FTS con sus entradas: mandos a 50 Hz, GNSS a 10 Hz, batería a 1 Hz y vigilancia cada 10 ms. */
class Fts : public ::testing::Test
{
protected:
  void SetUp() override
  {
    ASSERT_TRUE(load(volume, volume_bytes(kSquare)));
    fts = FtsLogic(FtsParams{}, volume);
    fix = GnssFix{3, 12, kLat, kLon, 160000, 1500};
  }

  /** Avanza ms. Devuelve el instante del disparo, o 0 si no lo hay. */
  uint32_t run(uint32_t ms)
  {
    uint32_t fired = 0;
    for (const uint32_t end = now + ms; now < end; ) {
      now += 10;
      if (radio && now % 20 == 0) {
        fts.on_switches(a, b, now);
        fts.on_link_quality(99);
      }
      if (gnss && now % 100 == 0) {
        fts.on_gnss(fix, now);
      }
      if (now % 1000 == 0) {
        fts.on_battery(battery_mv, now);
      }
      if (!fired && fts.cut()) {
        fired = now;
      }
      fts.tick(now);
    }
    return fired;
  }

  void test_and_arm()
  {
    run(1500);
    b = Switch::HIGH;
    run(700);
    b = Switch::LOW;
    run(100);
    a = Switch::HIGH;
    run(700);
    ASSERT_EQ(fts.status().state, FtsState::ARMED);
  }

  void go_outside() {fix.lat_e7 = kLat + kHalf + 1000;}

  Volume volume;
  FtsLogic fts{FtsParams{}, volume};
  GnssFix fix;
  Switch a{Switch::LOW}, b{Switch::LOW};
  bool radio{true}, gnss{true};
  uint16_t battery_mv{8000};
  uint32_t now{0};
};

std::vector<uint8_t> crsf_frame(uint8_t type, const std::vector<uint8_t> & payload)
{
  std::vector<uint8_t> f{CrsfParser::kSync, static_cast<uint8_t>(payload.size() + 2), type};
  f.insert(f.end(), payload.begin(), payload.end());
  f.push_back(crc8_dvb_s2(f.data() + 2, payload.size() + 1));
  return f;
}

std::vector<uint8_t> crsf_channels(const std::vector<uint16_t> & values)
{
  std::vector<uint8_t> payload(22, 0);
  for (std::size_t i = 0; i < 16; ++i) {
    const unsigned v = i < values.size() ? values[i] : 992;
    for (std::size_t bit = 0; bit < 11; ++bit) {
      if (v & (1U << bit)) {
        payload[(11 * i + bit) / 8] = static_cast<uint8_t>(payload[(11 * i + bit) / 8] | (1U << ((11 * i + bit) % 8)));
      }
    }
  }
  return crsf_frame(CrsfParser::kTypeChannels, payload);
}

int count_events(CrsfParser & p, const std::vector<uint8_t> & bytes, CrsfParser::Event wanted)
{
  int n = 0;
  for (const uint8_t x : bytes) {
    n += p.push(x) == wanted;
  }
  return n;
}

}  // namespace

TEST(Crc, KnownValues)
{
  const std::string s = "123456789";
  const auto * d = reinterpret_cast<const uint8_t *>(s.data());
  EXPECT_EQ(crc32(d, s.size()), 0xCBF43926U);
  EXPECT_EQ(crc16_ccitt(d, s.size()), 0x29B1U);
  EXPECT_EQ(crc8_dvb_s2(d, s.size()), 0xBCU);
}

// ------------------------------------------------------------------ volumen de contingencia (SR-FTS-002, 006)

TEST(VolumeTest, InsideOutsideAndBorder)
{
  Volume v;
  ASSERT_TRUE(load(v, volume_bytes(kSquare)));
  EXPECT_TRUE(v.intact());
  EXPECT_TRUE(v.contains(kLat, kLon, 160000));
  EXPECT_TRUE(v.contains(kLat + kHalf, kLon, 160000));          // sobre un lado
  EXPECT_TRUE(v.contains(kLat - kHalf, kLon - kHalf, 160000));  // en un vértice
  EXPECT_FALSE(v.contains(kLat + kHalf + 1, kLon, 160000));
  EXPECT_FALSE(v.contains(kLat - kHalf - 1, kLon, 160000));
  EXPECT_FALSE(v.contains(kLat, kLon + kHalf + 1, 160000));
  EXPECT_FALSE(v.contains(kLat, kLon - kHalf - 1, 160000));
  EXPECT_FALSE(v.contains(kLat + kHalf, kLon + kHalf + 1, 160000));   // alineado con un lado, pero fuera de él
  EXPECT_FALSE(v.contains(kLat + kHalf + 1, kLon + kHalf, 160000));
  EXPECT_FALSE(v.contains(0, 0, 160000));                       // muy lejos: sin desbordar
  EXPECT_FALSE(v.contains(kLat, 1800000000, 160000));
}

TEST(VolumeTest, Ceiling)
{
  Volume v;
  ASSERT_TRUE(load(v, volume_bytes(kSquare)));
  EXPECT_TRUE(v.contains(kLat, kLon, kCeiling));
  EXPECT_FALSE(v.contains(kLat, kLon, kCeiling + 1));
}

TEST(VolumeTest, ConcavePolygonBothDirections)
{
  // Una L: falta el cuadrante noreste
  std::vector<Vertex> ring{{kLat - kHalf, kLon - kHalf}, {kLat - kHalf, kLon + kHalf}, {kLat, kLon + kHalf}, {kLat, kLon},
    {kLat + kHalf, kLon}, {kLat + kHalf, kLon - kHalf}};
  for (int turn = 0; turn < 2; ++turn) {
    Volume v;
    ASSERT_TRUE(load(v, volume_bytes(ring)));
    EXPECT_TRUE(v.contains(kLat - 5000, kLon + 5000, 0));
    EXPECT_TRUE(v.contains(kLat + 5000, kLon - 5000, 0));
    EXPECT_FALSE(v.contains(kLat + 5000, kLon + 5000, 0));
    EXPECT_TRUE(v.contains(kLat, kLon - 5000, 0));              // a la altura de un vértice
    ring = std::vector<Vertex>(ring.rbegin(), ring.rend());
  }
}

TEST(VolumeTest, RejectsBadData)
{
  Volume v;
  const std::vector<uint8_t> good = volume_bytes(kSquare);
  EXPECT_FALSE(v.intact());
  EXPECT_FALSE(v.contains(kLat, kLon, 0));
  EXPECT_FALSE(v.load(good.data(), good.size(), 1234));         // CRC
  EXPECT_FALSE(v.load(good.data(), 5, 0));                      // corto
  std::vector<uint8_t> b = good;
  b[0] = 2;
  EXPECT_FALSE(load(v, b));                                     // versión
  b = good;
  b[1] = 5;
  EXPECT_FALSE(load(v, b));                                     // número de vértices
  EXPECT_FALSE(load(v, volume_bytes({{kLat, kLon}, {kLat, kLon + 10}})));
  EXPECT_FALSE(load(v, volume_bytes(std::vector<Vertex>(33, Vertex{kLat, kLon}))));
  EXPECT_TRUE(load(v, volume_bytes(std::vector<Vertex>(32, Vertex{kLat, kLon}))));
  EXPECT_FALSE(load(v, volume_bytes({{kLat, kLon}, {kLat + 5000001, kLon}, {kLat, kLon + 10}})));
  EXPECT_FALSE(load(v, volume_bytes({{kLat, kLon}, {kLat, kLon - 5000001}, {kLat, kLon + 10}})));
  EXPECT_FALSE(v.intact());                                     // un intento fallido no deja el volumen anterior
  EXPECT_EQ(v.hash(), 0U);
}

// ------------------------------------------------------------------ enlace I-09 (CRSF)

TEST(Crsf, SwitchPositions)
{
  EXPECT_EQ(switch_position(172), Switch::LOW);
  EXPECT_EQ(switch_position(500), Switch::LOW);
  EXPECT_EQ(switch_position(992), Switch::MID);
  EXPECT_EQ(switch_position(1500), Switch::HIGH);
  EXPECT_EQ(switch_position(1811), Switch::HIGH);
  EXPECT_EQ(switch_position(0), Switch::MID);                   // ni un cero ni un 2047 son un interruptor
  EXPECT_EQ(switch_position(2047), Switch::MID);
}

TEST(Crsf, DecodesChannelsAndLinkQuality)
{
  CrsfParser p;
  const std::vector<uint16_t> values{1811, 172, 3, 2047, 1024, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 1555};
  EXPECT_EQ(count_events(p, crsf_channels(values), CrsfParser::Event::CHANNELS), 1);
  for (std::size_t i = 0; i < 16; ++i) {
    EXPECT_EQ(p.channel(i), values[i]) << i;
  }
  EXPECT_EQ(p.channel(16), 0);
  EXPECT_EQ(count_events(p, crsf_frame(0x14, {1, 2, 87, 4, 5, 6, 7, 8, 9, 10}), CrsfParser::Event::LINK), 1);
  EXPECT_EQ(p.link_quality(), 87);
}

TEST(Crsf, IgnoresOtherFramesAndWrongSizes)
{
  CrsfParser p;
  for (const auto & f : {crsf_frame(0x08, {1, 2, 3}), crsf_frame(0x16, {1, 2, 3}), crsf_frame(0x14, {1}), crsf_frame(0x02, {})}) {
    EXPECT_EQ(count_events(p, f, CrsfParser::Event::NONE), static_cast<int>(f.size()));
  }
  EXPECT_EQ(count_events(p, {0xC8, 1, 0xC8, 63}, CrsfParser::Event::NONE), 4);   // longitudes imposibles
  EXPECT_EQ(count_events(p, crsf_channels({172, 172}), CrsfParser::Event::CHANNELS), 1);
}

TEST(Crsf, EverySingleCorruptByteIsRejected)
{
  const std::vector<uint8_t> good = crsf_channels({172, 172});
  for (std::size_t i = 0; i < good.size(); ++i) {
    for (unsigned mask = 1; mask < 256; ++mask) {
      std::vector<uint8_t> f = good;
      f[i] = static_cast<uint8_t>(f[i] ^ mask);
      CrsfParser p;
      EXPECT_EQ(count_events(p, f, CrsfParser::Event::CHANNELS), 0) << i << " " << mask;
    }
  }
}

TEST(Crsf, RecoversAfterNoise)
{
  // El ruido imita un comienzo de trama largo, que se tragaría las siguientes si no se volviera a buscar dentro
  CrsfParser p;
  std::vector<uint8_t> stream{0x55, 0xC8, 62, 0x16, 1, 2, 3};
  for (int i = 0; i < 4; ++i) {
    const auto f = crsf_channels({1811, 172});
    stream.insert(stream.end(), f.begin(), f.end());
  }
  EXPECT_GE(count_events(p, stream, CrsfParser::Event::CHANNELS), 3);
  EXPECT_EQ(switch_position(p.channel(0)), Switch::HIGH);
}

// ------------------------------------------------------------------ prueba de prevuelo y armado (SR-FTS-003, 007)

TEST_F(Fts, NormalSequence)
{
  run(1500);
  FtsStatus s = fts.status();
  EXPECT_EQ(s.state, FtsState::DISARMED);
  EXPECT_TRUE(s.link_ok && s.gnss_ok && s.battery_ok && s.volume_ok && s.inside);
  EXPECT_FALSE(s.test_done);
  EXPECT_EQ(s.link_quality, 99);
  EXPECT_EQ(s.volume_hash, volume.hash());
  b = Switch::HIGH;
  EXPECT_EQ(run(5000), 0U);                                     // la prueba no corta
  EXPECT_TRUE(fts.status().test_done);
  b = Switch::LOW;
  run(100);
  a = Switch::HIGH;
  run(400);
  EXPECT_EQ(fts.status().state, FtsState::DISARMED);
  run(300);
  EXPECT_EQ(fts.status().state, FtsState::ARMED);
  a = Switch::LOW;
  run(700);
  EXPECT_EQ(fts.status().state, FtsState::DISARMED);
}

TEST_F(Fts, DoesNotArmWithoutTest)
{
  run(1500);
  a = Switch::HIGH;
  run(3000);
  EXPECT_EQ(fts.status().state, FtsState::DISARMED);
}

TEST_F(Fts, DoesNotArmIfSwitchWasOnAtPowerUp)
{
  a = Switch::HIGH;
  run(3000);
  b = Switch::HIGH;
  EXPECT_EQ(run(3000), 0U);
  b = Switch::LOW;
  run(3000);
  EXPECT_EQ(fts.status().state, FtsState::DISARMED);
  EXPECT_FALSE(fts.status().test_done);
}

TEST_F(Fts, DoesNotArmWithFireHeld)
{
  run(1500);
  b = Switch::HIGH;
  run(700);
  a = Switch::HIGH;
  EXPECT_EQ(run(3000), 0U);                                     // B seguía pulsado de la prueba
  EXPECT_EQ(fts.status().state, FtsState::DISARMED);
}

TEST_F(Fts, ArmsOnlyWithEverythingReady)
{
  run(1500);
  b = Switch::HIGH;
  run(700);
  b = Switch::LOW;
  run(700);
  a = Switch::HIGH;
  go_outside();
  run(1500);
  EXPECT_FALSE(fts.status().armed);                             // fuera del volumen
  fix.lat_e7 = kLat;
  gnss = false;
  run(1500);
  EXPECT_FALSE(fts.status().armed);                             // sin GNSS
  gnss = true;
  battery_mv = 6799;
  run(1500);
  EXPECT_FALSE(fts.status().armed);                             // batería baja
  EXPECT_EQ(fts.status().state, FtsState::FAULT);
  battery_mv = 6800;
  run(1500);
  EXPECT_TRUE(fts.status().armed);
}

TEST_F(Fts, InvalidVolumeIsAFault)
{
  Volume empty;
  fts = FtsLogic(FtsParams{}, empty);
  run(1500);
  EXPECT_EQ(fts.status().state, FtsState::FAULT);
  EXPECT_FALSE(fts.status().volume_ok);
  b = Switch::HIGH;
  run(700);
  b = Switch::LOW;
  run(700);
  a = Switch::HIGH;
  run(1000);
  EXPECT_FALSE(fts.status().armed);
}

// ------------------------------------------------------------------ disparo del piloto (SR-FTS-001, 002, 003)

TEST_F(Fts, PilotFiresAfterHold)
{
  test_and_arm();
  const uint32_t start = now;
  b = Switch::HIGH;
  const uint32_t fired = run(1000);
  ASSERT_NE(fired, 0U);
  EXPECT_GE(fired - start, 500U);
  EXPECT_LE(fired - start, 540U);                               // en la misma trama que cumple los 0,5 s
  EXPECT_EQ(fts.status().state, FtsState::TRIGGERED);
  EXPECT_EQ(fts.status().cause, Cause::PILOT);
}

TEST_F(Fts, TriggerIsLatched)
{
  test_and_arm();
  b = Switch::HIGH;
  run(1000);
  a = Switch::LOW;
  b = Switch::LOW;
  run(3000);
  go_outside();
  run(3000);
  radio = gnss = false;
  battery_mv = 0;
  run(3000);
  EXPECT_TRUE(fts.cut());
  EXPECT_EQ(fts.status().cause, Cause::PILOT);
  EXPECT_EQ(fts.status().state, FtsState::TRIGGERED);
}

TEST_F(Fts, FireWithoutArmDoesNothing)
{
  run(1500);
  b = Switch::HIGH;
  EXPECT_EQ(run(10000), 0U);
}

TEST_F(Fts, ShortPulsesDoNotFire)
{
  test_and_arm();
  for (int i = 0; i < 50; ++i) {
    b = Switch::HIGH;
    EXPECT_EQ(run(480), 0U);
    b = i % 2 ? Switch::LOW : Switch::MID;
    EXPECT_EQ(run(20), 0U);
  }
}

TEST_F(Fts, FireNeedsArmSwitchStillOn)
{
  test_and_arm();
  a = Switch::MID;
  b = Switch::HIGH;
  EXPECT_EQ(run(3000), 0U);
  EXPECT_TRUE(fts.status().armed);
}

TEST_F(Fts, LinkGapRestartsTheHold)
{
  test_and_arm();
  b = Switch::HIGH;
  EXPECT_EQ(run(400), 0U);
  radio = false;
  EXPECT_EQ(run(300), 0U);
  radio = true;
  EXPECT_EQ(run(400), 0U);                                      // 800 ms en total, pero no seguidos
  EXPECT_NE(run(200), 0U);
}

TEST_F(Fts, FireWithHeavyPacketLoss)
{
  // Se pierden 4 de cada 5 tramas de un enlace de 25 Hz: huecos de 200 ms
  test_and_arm();
  radio = false;
  const uint32_t start = now;
  for (int i = 0; i < 6 && !fts.cut(); ++i) {
    run(200);
    fts.on_switches(Switch::HIGH, Switch::HIGH, now);
  }
  EXPECT_TRUE(fts.cut());
  EXPECT_LE(now - start, 1000U);
}

// ------------------------------------------------------------------ disparo por volumen (SR-FTS-002, 003)

TEST_F(Fts, FiresAfterConsecutiveFixesOutside)
{
  test_and_arm();
  go_outside();
  const uint32_t start = now;
  const uint32_t fired = run(2000);
  ASSERT_NE(fired, 0U);
  EXPECT_GE(fired - start, 400U);
  EXPECT_LE(fired - start, 500U);                               // la quinta posición, a 10 Hz
  EXPECT_EQ(fts.status().cause, Cause::VOLUME);
}

TEST_F(Fts, FiresAboveTheCeiling)
{
  test_and_arm();
  fix.alt_amsl_mm = kCeiling + 1000;
  EXPECT_NE(run(1000), 0U);
}

TEST_F(Fts, FiresOutsideWithoutLink)
{
  test_and_arm();
  radio = false;
  run(5000);
  go_outside();
  EXPECT_NE(run(1000), 0U);
}

TEST_F(Fts, FewerFixesOutsideDoNotFire)
{
  test_and_arm();
  for (int i = 0; i < 20; ++i) {
    go_outside();
    EXPECT_EQ(run(400), 0U);                                    // cuatro seguidas
    fix.lat_e7 = kLat;
    EXPECT_EQ(run(100), 0U);
  }
}

TEST_F(Fts, PoorFixesDoNotCount)
{
  for (int bad = 0; bad < 3; ++bad) {
    test_and_arm();
    go_outside();
    fix.fix_type = bad == 0 ? 2 : 3;
    fix.satellites = bad == 1 ? 5 : 12;
    fix.hacc_mm = bad == 2 ? 10001 : 1500;
    EXPECT_EQ(run(5000), 0U) << bad;
    EXPECT_FALSE(fts.status().gnss_ok);
    SetUp();
    now = 0;
    a = Switch::LOW;
  }
}

TEST_F(Fts, PoorFixesInBetweenDoNotHideAFlyAway)
{
  test_and_arm();
  go_outside();
  uint32_t fired = 0;
  for (int i = 0; i < 20 && !fired; ++i) {
    fix.hacc_mm = i % 2 ? 50000 : 1500;
    fired = run(100);
  }
  EXPECT_NE(fired, 0U);
}

TEST_F(Fts, GnssGapRestartsTheCount)
{
  test_and_arm();
  go_outside();
  run(400);
  gnss = false;
  run(1500);
  gnss = true;
  EXPECT_EQ(run(400), 0U);
  EXPECT_NE(run(100), 0U);
}

TEST_F(Fts, LateFixRestartsTheCountEvenWithoutTick)
{
  test_and_arm();
  go_outside();
  for (int i = 0; i < 4; ++i) {
    fts.on_gnss(fix, now);
  }
  fts.on_gnss(fix, now + 1200);
  EXPECT_FALSE(fts.cut());
}

TEST_F(Fts, OutsideWhileDisarmedDoesNotFire)
{
  run(1500);
  go_outside();
  EXPECT_EQ(run(5000), 0U);
}

// ------------------------------------------------------------------ fallos del propio FTS (ADR-004, SR-FTS-005, 008)

TEST_F(Fts, LosingLinkGnssAndBatteryDoesNotFire)
{
  test_and_arm();
  radio = gnss = false;
  battery_mv = 0;
  EXPECT_EQ(run(60000), 0U);
  const FtsStatus s = fts.status();
  EXPECT_FALSE(s.link_ok || s.gnss_ok || s.battery_ok);
  EXPECT_EQ(s.link_quality, 0);
  EXPECT_EQ(s.state, FtsState::FAULT);
  EXPECT_TRUE(s.armed);
}

TEST_F(Fts, BatteryReadingsMustKeepComing)
{
  run(1500);
  EXPECT_TRUE(fts.status().battery_ok);
  fts.tick(now + 2500);
  EXPECT_FALSE(fts.status().battery_ok);
}

TEST_F(Fts, PilotCanStillFireWithAFault)
{
  test_and_arm();
  reinterpret_cast<uint8_t *>(&volume)[Volume::kHeaderBytes + 3] ^= 0x80;   // un bit de la memoria del volumen
  run(50);
  EXPECT_FALSE(volume.contains(kLat, kLon, 160000));            // «fuera» sin haberse movido
  EXPECT_EQ(run(3000), 0U);                                     // y aun así no corta
  EXPECT_EQ(fts.status().state, FtsState::FAULT);
  go_outside();
  EXPECT_EQ(run(3000), 0U);                                     // sin volumen fiable no hay disparo automático
  b = Switch::HIGH;
  EXPECT_NE(run(1000), 0U);
}

TEST_F(Fts, ClockWrapAround)
{
  now = 0xFFFFFFFFU - 1000U - (0xFFFFFFFFU - 1000U) % 1000U - 4000U;
  test_and_arm();                                               // el contador de ms da la vuelta a los 49 días
  const uint32_t before = 0xFFFFFF00U;
  fts.on_switches(Switch::HIGH, Switch::LOW, before);
  fts.on_switches(Switch::HIGH, Switch::HIGH, before + 100);
  fts.on_switches(Switch::HIGH, Switch::HIGH, before + 300);    // ya ha dado la vuelta
  EXPECT_FALSE(fts.cut());
  fts.on_switches(Switch::HIGH, Switch::HIGH, before + 500);
  fts.on_switches(Switch::HIGH, Switch::HIGH, before + 600);
  EXPECT_TRUE(fts.cut());
}

// ------------------------------------------------------------------ estado I-08

TEST(StatusFrame, RoundTrip)
{
  FtsStatus s;
  s.state = FtsState::TRIGGERED;
  s.cause = Cause::VOLUME;
  s.fix_type = 3;
  s.satellites = 14;
  s.inside = true;
  s.battery_mv = 8123;
  s.link_quality = 77;
  s.volume_hash = 0xDEADBEEF;
  for (unsigned flag = 0; flag <= 6; ++flag) {                  // cada indicador por separado, y ninguno
    s.test_done = flag == 0;
    s.link_ok = flag == 1;
    s.gnss_ok = flag == 2;
    s.battery_ok = flag == 3;
    s.volume_ok = flag == 4;
    s.armed = flag == 5;
    uint8_t f[kStatusFrameBytes];
    encode_status(s, f);
    StatusFrameParser p;
    int frames = 0;
    for (const uint8_t x : f) {
      frames += p.push(x);
    }
    ASSERT_EQ(frames, 1);
    const FtsStatus & r = p.status();
    EXPECT_EQ(r.state, s.state);
    EXPECT_EQ(r.cause, s.cause);
    EXPECT_EQ(r.fix_type, 3);
    EXPECT_EQ(r.satellites, 14);
    EXPECT_TRUE(r.inside);
    EXPECT_EQ(r.battery_mv, 8123);
    EXPECT_EQ(r.link_quality, 77);
    EXPECT_EQ(r.volume_hash, 0xDEADBEEFU);
    EXPECT_EQ(r.test_done, s.test_done);
    EXPECT_EQ(r.link_ok, s.link_ok);
    EXPECT_EQ(r.gnss_ok, s.gnss_ok);
    EXPECT_EQ(r.battery_ok, s.battery_ok);
    EXPECT_EQ(r.volume_ok, s.volume_ok);
    EXPECT_EQ(r.armed, s.armed);
  }
}

TEST(StatusFrame, RejectsCorruptionAndResynchronises)
{
  uint8_t good[kStatusFrameBytes];
  encode_status(FtsStatus{}, good);
  for (std::size_t i = 0; i < kStatusFrameBytes; ++i) {
    for (unsigned bit = 0; bit < 8; ++bit) {
      StatusFrameParser p;
      int frames = 0;
      for (std::size_t k = 0; k < kStatusFrameBytes; ++k) {
        frames += p.push(static_cast<uint8_t>(k == i ? good[k] ^ (1U << bit) : good[k]));
      }
      EXPECT_EQ(frames, 0) << i << " " << bit;
      for (int copy = 0; copy < 2; ++copy) {
        for (const uint8_t x : good) {
          frames += p.push(x);
        }
      }
      EXPECT_GE(frames, 1) << i << " " << bit;
    }
  }
}

TEST(StatusFrame, RejectsUnknownValuesWithGoodCrc)
{
  for (const std::size_t at : {std::size_t{2}, std::size_t{3}, std::size_t{4}}) {
    uint8_t f[kStatusFrameBytes];
    encode_status(FtsStatus{}, f);
    f[at] = 9;
    const uint16_t crc = crc16_ccitt(f + 2, kStatusFrameBytes - 4);
    f[kStatusFrameBytes - 2] = static_cast<uint8_t>(crc & 0xFF);
    f[kStatusFrameBytes - 1] = static_cast<uint8_t>(crc >> 8);
    StatusFrameParser p;
    for (const uint8_t x : f) {
      EXPECT_FALSE(p.push(x));
    }
  }
}

// ------------------------------------------------------------------ valoración en el companion (SR-MSN-010)

TEST(Assessment, Reasons)
{
  FtsStatus s;
  s.state = FtsState::ARMED;
  s.gnss_ok = s.battery_ok = s.volume_ok = s.test_done = s.link_ok = true;
  EXPECT_EQ(unhealthy_reason(true, s), "");
  EXPECT_EQ(unhealthy_reason(false, s), "sin datos");
  s.link_ok = false;
  EXPECT_EQ(unhealthy_reason(true, s), "");                     // el disparo automático sigue activo
  s.gnss_ok = false;
  EXPECT_EQ(unhealthy_reason(true, s), "sin GNSS");
  s.battery_ok = false;
  EXPECT_EQ(unhealthy_reason(true, s), "batería baja");
  s.volume_ok = false;
  EXPECT_EQ(unhealthy_reason(true, s), "volumen de contingencia no válido");
  s.gnss_ok = s.battery_ok = s.volume_ok = true;
  s.state = FtsState::DISARMED;
  EXPECT_EQ(unhealthy_reason(true, s), "sin armar");
  s.test_done = false;
  EXPECT_EQ(unhealthy_reason(true, s), "falta la prueba de prevuelo");
  s.state = FtsState::TRIGGERED;
  EXPECT_EQ(unhealthy_reason(true, s), "disparado");
}
