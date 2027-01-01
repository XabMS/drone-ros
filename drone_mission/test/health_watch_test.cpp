// Tests de la vigilancia de nodos (SR-MSN-009) y del regreso si cae mission_manager (SR-MSN-013-D).

#include <gtest/gtest.h>

#include "drone_mission/health_watch.hpp"

using namespace drone_mission;

namespace
{

VehicleInputs flying(uint8_t mode = nav::kAutoLoiter)
{
  VehicleInputs in;
  in.status_valid = true;
  in.armed = true;
  in.nav_state = mode;
  return in;
}

/** Envía el estado a 2 Hz durante 5 s y deja de hacerlo en t = 5. */
ReturnGuard guard_after(State last)
{
  ReturnGuard g{ReturnGuardParams{}};
  for (double t = 0.0; t <= 5.0; t += 0.5) {
    g.on_mission_state(last, t);
    EXPECT_FALSE(g.step(flying(), t));
  }
  return g;
}

}  // namespace

TEST(NodeWatch, DetectaElNodoCalladoYSuRecuperacion)
{
  NodeWatch w({"a", "b"}, 3.0, 10.0, 0.0);
  w.beat("a", 4.0);
  w.beat("desconocido", 4.0);
  auto s = w.status(6.5);
  ASSERT_EQ(s.size(), 2u);
  EXPECT_TRUE(s[0].healthy);
  EXPECT_TRUE(s[1].healthy);            // aún en el margen de arranque
  s = w.status(10.5);
  EXPECT_FALSE(s[0].healthy);
  EXPECT_FALSE(s[1].healthy);           // nunca envió nada: cuenta desde el inicio
  EXPECT_DOUBLE_EQ(s[1].age_s, 10.5);
  w.beat("b", 11.0);
  EXPECT_TRUE(w.status(11.0)[1].healthy);
}

TEST(ReturnGuard, OrdenaRegresoSiMissionManagerCalla)
{
  ReturnGuard g = guard_after(State::CRUISE);
  EXPECT_FALSE(g.step(flying(), 6.9));
  EXPECT_TRUE(g.step(flying(), 7.1));
  EXPECT_TRUE(g.return_ordered());
}

TEST(ReturnGuard, CubreTodasLasFasesAlMando)
{
  for (State s : {State::ARMING, State::TAKEOFF, State::CRUISE, State::APPROACH, State::DROP, State::RETURN}) {
    ReturnGuard g = guard_after(s);
    EXPECT_TRUE(g.step(flying(nav::kAutoTakeoff), 7.1)) << to_string(s);
  }
}

TEST(ReturnGuard, ReenviaHastaVerElRegresoYNoRepite)
{
  ReturnGuard g = guard_after(State::CRUISE);
  EXPECT_TRUE(g.step(flying(), 7.1));
  EXPECT_FALSE(g.step(flying(), 8.0));
  EXPECT_TRUE(g.step(flying(), 9.2));
  EXPECT_FALSE(g.step(flying(nav::kAutoRtl), 9.5));
  EXPECT_EQ(g.phase(), ReturnGuard::Phase::DONE);
  // el piloto pausa el regreso: no se le quita el control
  EXPECT_FALSE(g.step(flying(), 20.0));
}

TEST(ReturnGuard, DetectaUnReinicioEnVuelo)
{
  ReturnGuard g = guard_after(State::CRUISE);
  g.on_mission_state(State::PREFLIGHT, 5.8);   // reiniciado antes del tiempo máximo
  EXPECT_TRUE(g.step(flying(), 5.9));
}

TEST(ReturnGuard, AbortarElArmadoNoEsUnReinicio)
{
  ReturnGuard g = guard_after(State::ARMING);
  g.on_mission_state(State::PREFLIGHT, 5.5);
  g.on_mission_state(State::PREFLIGHT, 6.0);
  EXPECT_FALSE(g.step(flying(nav::kAutoTakeoff), 60.0));   // el piloto despega después por su cuenta
}

TEST(ReturnGuard, NoActuaEnContingenciaNiSinMision)
{
  for (State s : {State::CONTINGENCY, State::COMPLETED, State::PREFLIGHT}) {
    ReturnGuard g = guard_after(s);
    EXPECT_FALSE(g.step(flying(), 60.0)) << to_string(s);
  }
  ReturnGuard never{ReturnGuardParams{}};
  EXPECT_FALSE(never.step(flying(), 60.0));
}

TEST(ReturnGuard, NoQuitaElControlAlPiloto)
{
  ReturnGuard g = guard_after(State::CRUISE);
  EXPECT_FALSE(g.step(flying(nav::kPosCtl), 7.1));
  EXPECT_FALSE(g.step(flying(), 30.0));        // suelta los mandos en Hold: sigue decidiendo el piloto
  EXPECT_FALSE(g.return_ordered());
}

TEST(ReturnGuard, EsperaAEstarEnElAireYAConocerElModo)
{
  ReturnGuard g = guard_after(State::TAKEOFF);
  VehicleInputs in = flying(nav::kAutoTakeoff);
  in.landed = true;
  EXPECT_FALSE(g.step(in, 7.1));
  in.landed = false;
  in.status_valid = false;
  EXPECT_FALSE(g.step(in, 7.2));
  in.status_valid = true;
  EXPECT_TRUE(g.step(in, 7.3));
}

TEST(ReturnGuard, SeRearmaTrasElDesarmado)
{
  ReturnGuard g = guard_after(State::CRUISE);
  EXPECT_TRUE(g.step(flying(), 7.1));
  VehicleInputs off = flying();
  off.armed = false;
  EXPECT_FALSE(g.step(off, 50.0));
  EXPECT_FALSE(g.return_ordered());
  EXPECT_FALSE(g.step(flying(), 60.0));        // otro vuelo, sin misión
  g.on_mission_state(State::CRUISE, 61.0);
  EXPECT_FALSE(g.step(flying(), 62.0));
  EXPECT_TRUE(g.step(flying(), 63.1));
}
