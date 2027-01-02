#include "drone_fts/volume.hpp"

#include "drone_fts/crc.hpp"

namespace drone_fts
{

namespace
{

int32_t read_i32(const uint8_t * p)
{
  const uint32_t v = static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
    (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
  return static_cast<int32_t>(v);
}

int64_t abs64(int64_t v)
{
  return v < 0 ? -v : v;
}

bool within(const Vertex & a, int32_t lat_e7, int32_t lon_e7, int64_t span)
{
  return abs64(static_cast<int64_t>(lat_e7) - a.lat_e7) <= span &&
         abs64(static_cast<int64_t>(lon_e7) - a.lon_e7) <= span;
}

}  // namespace

Vertex Volume::vertex(std::size_t i) const
{
  const uint8_t * p = raw_ + kHeaderBytes + 8 * i;
  return Vertex{read_i32(p), read_i32(p + 4)};
}

bool Volume::load(const uint8_t * data, std::size_t len, uint32_t expected_crc)
{
  len_ = 0;
  hash_ = 0;
  if (len < kHeaderBytes || len > kMaxBytes || data[0] != kVersion) {
    return false;
  }
  const std::size_t n = data[1];
  if (n < 3 || len != kHeaderBytes + 8 * n || crc32(data, len) != expected_crc) {
    return false;
  }
  for (std::size_t i = 0; i < len; ++i) {
    raw_[i] = data[i];
  }
  const Vertex first = vertex(0);
  for (std::size_t i = 1; i < n; ++i) {
    const Vertex v = vertex(i);
    if (!within(first, v.lat_e7, v.lon_e7, kMaxVertexSpanE7)) {   // evita desbordar los productos de contains()
      return false;
    }
  }
  len_ = len;
  hash_ = expected_crc;
  return true;
}

bool Volume::intact() const
{
  return len_ != 0 && crc32(raw_, len_) == hash_;
}

bool Volume::contains(int32_t lat_e7, int32_t lon_e7, int32_t alt_amsl_mm) const
{
  if (len_ == 0 || alt_amsl_mm > read_i32(raw_ + 2)) {
    return false;
  }
  if (!within(vertex(0), lat_e7, lon_e7, kMaxPositionSpanE7)) {
    return false;
  }
  const std::size_t n = (len_ - kHeaderBytes) / 8;
  bool inside = false;
  Vertex a = vertex(n - 1);
  for (std::size_t i = 0; i < n; ++i) {
    const Vertex b = vertex(i);
    // Coordenadas relativas a la aeronave: x = longitud, y = latitud
    const int64_t ax = static_cast<int64_t>(a.lon_e7) - lon_e7, ay = static_cast<int64_t>(a.lat_e7) - lat_e7;
    const int64_t bx = static_cast<int64_t>(b.lon_e7) - lon_e7, by = static_cast<int64_t>(b.lat_e7) - lat_e7;
    const int64_t cross = ax * by - ay * bx;
    if (cross == 0 && ax * bx <= 0 && ay * by <= 0) {
      return true;   // sobre el borde
    }
    // Semirrecta hacia el este: cuenta los lados que cruza
    if ((ay > 0) != (by > 0) && (cross > 0) == (by > ay)) {
      inside = !inside;
    }
    a = b;
  }
  return inside;
}

}  // namespace drone_fts
