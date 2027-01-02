// drone_fts — volumen de contingencia en el FTS (SR-FTS-002, SR-FTS-006). IDAL B.
//
// Aritmética entera y código propio, sin drone_core: la geovalla del FTS no comparte software con la de la misión
// ni con la de PX4 (ADR-002, análisis de modo común).
#pragma once

#include <cstddef>
#include <cstdint>

namespace drone_fts
{

struct Vertex {
  int32_t lat_e7{0};
  int32_t lon_e7{0};
};

class Volume
{
public:
  static constexpr std::size_t kMaxVertices = 32;
  static constexpr std::size_t kHeaderBytes = 6;
  static constexpr std::size_t kMaxBytes = kHeaderBytes + 8 * kMaxVertices;
  static constexpr uint8_t kVersion = 1;
  /** Distancia máxima en cada eje al primer vértice: 0,5 grados para los vértices y 1 para la aeronave. */
  static constexpr int64_t kMaxVertexSpanE7 = 5000000;
  static constexpr int64_t kMaxPositionSpanE7 = 10000000;

  /**
   * Carga el volumen (formato en DOC-06 §6, lo genera drone_fts_config) y comprueba que su CRC-32 es el esperado.
   * Si algo no cuadra, queda sin volumen y devuelve false.
   */
  bool load(const uint8_t * data, std::size_t len, uint32_t expected_crc);

  /** Repite el CRC de lo guardado: detecta una memoria corrompida en vuelo. false si no hay volumen cargado. */
  bool intact() const;

  /** true si la posición está dentro del polígono (el borde cuenta como dentro) y no por encima del techo. */
  bool contains(int32_t lat_e7, int32_t lon_e7, int32_t alt_amsl_mm) const;

  /** CRC-32 del volumen cargado, 0 si no hay. Debe coincidir con contingency_hash de la configuración activa. */
  uint32_t hash() const {return hash_;}

private:
  Vertex vertex(std::size_t i) const;

  uint8_t raw_[kMaxBytes]{};
  std::size_t len_{0};
  uint32_t hash_{0};
};

}  // namespace drone_fts
