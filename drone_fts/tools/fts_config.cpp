// drone_fts_config — genera el volumen de contingencia que se graba en el FTS (SR-FTS-006, DOC-06 §6).
//   drone_fts_config <ops_dir> <ciudad> <salida.bin>
//
// El fichero lleva el volumen y, al final, su CRC-32 (4 bytes, little endian). Ese CRC es el contingency_hash que
// publica config_manager: mission_manager no deja iniciar si no coincide con el del FTS.

#include <cstdint>
#include <cstdio>
#include <fstream>
#include <string>

#include "drone_core/ops_config.hpp"
#include "drone_fts/volume.hpp"

int main(int argc, char ** argv)
{
  if (argc != 4) {
    std::fprintf(stderr, "uso: %s <ops_dir> <ciudad> <salida.bin>\n", argv[0]);
    return 2;
  }
  const drone_core::OpsLoadResult r = drone_core::load_ops_config(argv[1], argv[2]);
  if (!r.ok) {
    std::fprintf(stderr, "%s\n", r.errors.front().c_str());
    return 1;
  }
  std::string bytes = drone_core::contingency_payload(r.config);
  const uint32_t hash = r.config.contingency_hash;
  // Se comprueba con el código del propio FTS antes de escribirlo
  drone_fts::Volume volume;
  if (!volume.load(reinterpret_cast<const uint8_t *>(bytes.data()), bytes.size(), hash)) {
    std::fprintf(stderr, "El FTS no admite el volumen de contingencia de '%s'\n", argv[2]);
    return 1;
  }
  for (unsigned shift = 0; shift < 32; shift += 8) {
    bytes.push_back(static_cast<char>((hash >> shift) & 0xFFU));
  }
  std::ofstream out(argv[3], std::ios::binary);
  out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
  out.close();
  if (!out) {
    std::fprintf(stderr, "No se puede escribir %s\n", argv[3]);
    return 1;
  }
  std::printf("%s: %zu bytes, hash 0x%08X\n", argv[3], bytes.size(), hash);
  return 0;
}
