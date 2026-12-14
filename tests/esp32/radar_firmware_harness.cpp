// Command line front end to RadarFirmware for the Python tests.
//   open FILE                      -> "ok VERSION BANK_SIZE LOADER_OFFSET LOADER_SIZE" or "rejected"
//   dump FILE GENERATION CHUNK     -> the expanded bank on stdout, read CHUNK bytes at a time
//   slice FILE GENERATION OFFSET N -> bank bytes [OFFSET, OFFSET+N) on stdout, or "range" on error
//   crc FILE GENERATION            -> bank_crc32 in hex
#include "radar_firmware.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

int main(int argc, char **argv) {
  if (argc < 3) return 2;
  std::vector<uint8_t> data;
  FILE *file = std::fopen(argv[2], "rb");
  if (!file) return 2;
  uint8_t buffer[4096];
  size_t count;
  while ((count = std::fread(buffer, 1, sizeof(buffer), file)) > 0) data.insert(data.end(), buffer, buffer + count);
  std::fclose(file);
  // Exactly-sized heap copy: the sanitizer then catches any read past the end.
  uint8_t *copy = static_cast<uint8_t *>(std::malloc(data.size() ? data.size() : 1));
  std::memcpy(copy, data.data(), data.size());
  fp2_wire::RadarFirmware firmware;
  const bool opened = firmware.open(copy, data.size());
  const char *command = argv[1];
  int status = 0;
  if (!std::strcmp(command, "open")) {
    if (opened)
      std::printf("ok %u %u %u %u\n", firmware.version(), firmware.bank_size(), firmware.loader_offset(),
                  firmware.loader_size());
    else
      std::printf("rejected\n");
  } else if (!opened) {
    status = 3;
  } else if (!std::strcmp(command, "dump") && argc == 5) {
    const uint32_t generation = std::strtoul(argv[3], nullptr, 0);
    const size_t chunk = std::strtoul(argv[4], nullptr, 0);
    std::vector<uint8_t> out(chunk);
    for (uint32_t offset = 0; offset < firmware.bank_size(); offset += chunk) {
      const size_t n = firmware.bank_size() - offset < chunk ? firmware.bank_size() - offset : chunk;
      if (!firmware.read(generation, offset, out.data(), n)) return 4;
      std::fwrite(out.data(), 1, n, stdout);
    }
  } else if (!std::strcmp(command, "slice") && argc == 6) {
    const size_t n = std::strtoul(argv[5], nullptr, 0);
    std::vector<uint8_t> out(n ? n : 1);
    if (firmware.read(std::strtoul(argv[3], nullptr, 0), std::strtoul(argv[4], nullptr, 0), out.data(), n))
      std::fwrite(out.data(), 1, n, stdout);
    else
      std::printf("range");
  } else if (!std::strcmp(command, "crc") && argc == 4) {
    std::printf("%08x\n", firmware.bank_crc32(std::strtoul(argv[3], nullptr, 0)));
  } else {
    status = 2;
  }
  std::free(copy);
  return status;
}
