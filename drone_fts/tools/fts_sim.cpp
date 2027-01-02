// fts_sim — FTS simulado: la lógica del microcontrolador en un proceso propio, sin ROS 2 ni PX4 (hito S5).
//
//   fts_sim <volumen.bin> <puerto_mundo> <puerto_crsf> <puerto_corte> <pty_estado>
//
// Entradas (UDP en 127.0.0.1): mundo, líneas de texto con lo que medirían sus sensores
//     GNSS <tipo> <satélites> <lat_e7> <lon_e7> <alt_mm> <hacc_mm>      BAT <mV>
//   y crsf, los bytes que entregaría el receptor de radio (I-09).
// Salidas: corte, «CUT 0|1» por UDP (I-07; 100 Hz si hay corte, 10 Hz si no), y el estado I-08 cada 200 ms por un
//   pseudoterminal enlazado en <pty_estado>, que fts_monitor abre como si fuera la UART.

#include <arpa/inet.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "drone_fts/crsf.hpp"
#include "drone_fts/fts_logic.hpp"
#include "drone_fts/status_frame.hpp"
#include "drone_fts/volume.hpp"

namespace
{

volatile std::sig_atomic_t g_stop = 0;

uint32_t now_ms()
{
  using std::chrono::steady_clock;
  static const steady_clock::time_point start = steady_clock::now();
  return static_cast<uint32_t>(
    std::chrono::duration_cast<std::chrono::milliseconds>(steady_clock::now() - start).count());
}

sockaddr_in local(int port)
{
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  a.sin_port = htons(static_cast<uint16_t>(port));
  return a;
}

int listen_on(int port)
{
  const int fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
  const sockaddr_in a = local(port);
  if (fd < 0 || bind(fd, reinterpret_cast<const sockaddr *>(&a), sizeof(a)) != 0) {
    std::perror("fts_sim: puerto UDP");
    std::exit(1);
  }
  return fd;
}

int open_pty(const std::string & link)
{
  const int fd = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
  const char * name = nullptr;
  if (fd < 0 || grantpt(fd) != 0 || unlockpt(fd) != 0 || (name = ptsname(fd)) == nullptr) {
    std::perror("fts_sim: pseudoterminal");
    std::exit(1);
  }
  termios t{};
  tcgetattr(fd, &t);
  cfmakeraw(&t);
  tcsetattr(fd, TCSANOW, &t);
  unlink(link.c_str());
  if (symlink(name, link.c_str()) != 0) {
    std::perror("fts_sim: enlace del pseudoterminal");
    std::exit(1);
  }
  return fd;
}

void read_world(const std::string & line, drone_fts::FtsLogic & logic)
{
  unsigned fix = 0, sats = 0, hacc = 0, mv = 0;
  int lat = 0, lon = 0, alt = 0;
  if (std::sscanf(line.c_str(), "GNSS %u %u %d %d %d %u", &fix, &sats, &lat, &lon, &alt, &hacc) == 6) {
    drone_fts::GnssFix f;
    f.fix_type = static_cast<uint8_t>(fix);
    f.satellites = static_cast<uint8_t>(sats);
    f.lat_e7 = lat;
    f.lon_e7 = lon;
    f.alt_amsl_mm = alt;
    f.hacc_mm = hacc;
    logic.on_gnss(f, now_ms());
  } else if (std::sscanf(line.c_str(), "BAT %u", &mv) == 1) {
    logic.on_battery(static_cast<uint16_t>(mv), now_ms());
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 6) {
    std::fprintf(stderr, "uso: %s <volumen.bin> <puerto_mundo> <puerto_crsf> <puerto_corte> <pty_estado>\n", argv[0]);
    return 2;
  }
  std::setvbuf(stdout, nullptr, _IOLBF, 0);
  std::signal(SIGINT, [](int) {g_stop = 1;});
  std::signal(SIGTERM, [](int) {g_stop = 1;});

  std::ifstream file(argv[1], std::ios::binary);
  const std::vector<char> bytes((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
  drone_fts::Volume volume;
  if (bytes.size() > 4) {
    const auto * data = reinterpret_cast<const uint8_t *>(bytes.data());
    const std::size_t len = bytes.size() - 4;
    uint32_t crc = 0;
    for (unsigned i = 0; i < 4; ++i) {
      crc |= static_cast<uint32_t>(data[len + i]) << (8 * i);
    }
    volume.load(data, len, crc);
  }
  // Sin un volumen válido arranca igualmente, en FALLO: así lo ve el companion por I-08
  drone_fts::FtsLogic logic(drone_fts::FtsParams{}, volume);
  drone_fts::CrsfParser crsf;
  std::printf("fts_sim: volumen 0x%08X %s\n", volume.hash(), volume.intact() ? "correcto" : "NO VALIDO");

  pollfd fds[2] = {{listen_on(std::atoi(argv[2])), POLLIN, 0}, {listen_on(std::atoi(argv[3])), POLLIN, 0}};
  const int cut_fd = socket(AF_INET, SOCK_DGRAM, 0);
  const sockaddr_in cut_addr = local(std::atoi(argv[4]));
  const std::string link = argv[5];
  const int pty = open_pty(link);

  const auto send_cut = [&]() {
      const char * text = logic.cut() ? "CUT 1" : "CUT 0";
      sendto(cut_fd, text, std::strlen(text), 0, reinterpret_cast<const sockaddr *>(&cut_addr), sizeof(cut_addr));
    };

  uint32_t last_cut = 0, last_status = 0, last_tick = 0;
  drone_fts::FtsStatus before = logic.status();
  while (!g_stop) {
    poll(fds, 2, 5);
    char buf[512];
    ssize_t n = 0;
    while ((n = recv(fds[0].fd, buf, sizeof(buf) - 1, 0)) > 0) {
      read_world(std::string(buf, static_cast<std::size_t>(n)), logic);
    }
    while ((n = recv(fds[1].fd, buf, sizeof(buf), 0)) > 0) {
      for (ssize_t i = 0; i < n; ++i) {
        switch (crsf.push(static_cast<uint8_t>(buf[i]))) {
          case drone_fts::CrsfParser::Event::CHANNELS:
            logic.on_switches(
              drone_fts::switch_position(crsf.channel(0)), drone_fts::switch_position(crsf.channel(1)), now_ms());
            break;
          case drone_fts::CrsfParser::Event::LINK:
            logic.on_link_quality(crsf.link_quality());
            break;
          case drone_fts::CrsfParser::Event::NONE:
            break;
        }
      }
    }
    const uint32_t now = now_ms();
    if (now - last_tick >= 5) {
      last_tick = now;
      logic.tick(now);
    }
    const drone_fts::FtsStatus s = logic.status();
    const bool fired = s.state == drone_fts::FtsState::TRIGGERED && before.state != s.state;
    if (fired || now - last_cut >= (logic.cut() ? 10U : 100U)) {
      last_cut = now;
      send_cut();
    }
    if (s.state != before.state || s.test_done != before.test_done || s.gnss_ok != before.gnss_ok ||
      s.link_ok != before.link_ok || s.inside != before.inside)
    {
      std::printf("%u ms: estado %u causa %u prueba %d enlace %d gnss %d dentro %d batería %u mV\n", now,
        static_cast<unsigned>(s.state), static_cast<unsigned>(s.cause), s.test_done, s.link_ok, s.gnss_ok, s.inside,
        s.battery_mv);
    }
    before = s;
    if (fired || now - last_status >= 200) {
      last_status = now;
      uint8_t frame[drone_fts::kStatusFrameBytes];
      drone_fts::encode_status(s, frame);
      if (write(pty, frame, sizeof(frame)) < 0) {
        tcflush(pty, TCOFLUSH);   // nadie lee: el estado es unidireccional y se pierde, como en la UART
      }
    }
  }
  unlink(link.c_str());
  return 0;
}
